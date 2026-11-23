using System;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.IO.Ports;
using System.Text;
using System.Text.RegularExpressions;

namespace ArmRemote
{
    internal sealed class Joint
    {
        public static readonly Joint[] All =
        {
            new Joint(1, "回转", "1", 200, 5, 360.0 / 4096),
            new Joint(2, "肩", "2", 200, 5, 360.0 / 4096),
            new Joint(3, "肘", "3", 200, 5, 360.0 / 4096),
            new Joint(5, "腕部俯仰", "p", 20, 5, 300.0 / 1024),
            new Joint(4, "夹爪", "g", 60, 5, 300.0 / 1024),
        };

        public readonly int Id, Step, Tolerance;
        public readonly string Name, Argument;
        public readonly double DegreesPerCount;

        private Joint(int id, string name, string argument, int step, int tolerance, double degrees)
        {
            Id = id;
            Name = name;
            Argument = argument;
            Step = step;
            Tolerance = tolerance;
            DegreesPerCount = degrees;
        }

        public int Delta(AxisState axis, int target)
        {
            if (target < axis.Min || target > axis.Max)
                throw new InvalidOperationException(Name + "的目标超出舵机行程。");
            return Math.Max(-Step, Math.Min(Step, target - axis.Position));
        }

        public string Angle(int counts)
        {
            return (counts * DegreesPerCount).ToString("0.0", CultureInfo.InvariantCulture) + "°";
        }
    }

    internal sealed class AxisState
    {
        private static readonly Regex Pattern = new Regex(
            @"\bAXIS id=(\d+) pos=(\d+) min=(\d+) max=(\d+) torque=(\d+) load=(\d+) temp=(\d+) moving=(\d+)",
            RegexOptions.CultureInvariant);

        public readonly int Id, Position, Min, Max;
        public readonly bool Moving;

        private AxisState(int id, int position, int min, int max, bool moving)
        {
            Id = id;
            Position = position;
            Min = min;
            Max = max;
            Moving = moving;
        }

        public static AxisState Parse(string line)
        {
            var match = Pattern.Match(line);
            if (!match.Success) return null;
            return new AxisState(Number(match, 1), Number(match, 2), Number(match, 3), Number(match, 4), Number(match, 8) != 0);
        }

        public AxisState AtPosition(int position)
        {
            return new AxisState(Id, position, Min, Max, true);
        }

        private static int Number(Match match, int index)
        {
            return int.Parse(match.Groups[index].Value, CultureInfo.InvariantCulture);
        }
    }

    internal sealed class MoveResult
    {
        public readonly AxisState Actual;
        public readonly int Target;
        public readonly string Error;

        public MoveResult(AxisState actual, int target, string error = null)
        {
            Actual = actual;
            Target = target;
            Error = error;
        }
    }

    internal sealed class ArmLink : IDisposable
    {
        private static readonly Regex MoveFeedback = new Regex(
            @"\bSMOVE (POS|DONE) id=(\d+)(?: result=(\d+))? pos=(-?\d+)", RegexOptions.CultureInvariant);
        private readonly SerialPort port;
        private readonly object writeLock = new object();
        private volatile bool stopRequested;
        public bool Continuous { get; private set; }

        public ArmLink(string name)
        {
            port = new SerialPort(name, 115200, Parity.None, 8, StopBits.One);
            port.DtrEnable = false;
            port.RtsEnable = false;
            port.Encoding = Encoding.UTF8;
            port.NewLine = "\n";
            port.ReadTimeout = 120;
            port.WriteTimeout = 500;
        }

        public void Open()
        {
            port.Open();
            Query("smove", line =>
            {
                Continuous = line.Contains("SMOVE READY");
                return Continuous || line.Contains("底盘动作已禁用") || line.Contains("未知命令") ||
                       line.Contains("未知指令");
            }, "主控没有回应。");
        }

        public AxisState ReadAxis(Joint joint)
        {
            AxisState axis = null;
            Query("saxis " + joint.Id, line =>
            {
                axis = AxisState.Parse(line);
                return axis != null && axis.Id == joint.Id;
            }, joint.Name + "位置没有回应。");
            if (axis.Min >= axis.Max || axis.Position < axis.Min || axis.Position > axis.Max)
                throw new InvalidDataException(joint.Name + "返回的位置超出舵机行程。");
            return axis;
        }

        public void BeginMove() { stopRequested = false; }

        public MoveResult Move(Joint joint, int desired, Action<AxisState> report)
        {
            AxisState initial = ReadSettledAxis(joint);
            if (Continuous) return MoveContinuously(joint, initial, desired, report);
            return SeekTarget(joint, initial, desired, delta =>
            {
                string cmd = "snudge " + joint.Argument + " " + delta.ToString(CultureInfo.InvariantCulture);
                string id = "ID " + joint.Id + "：";
                Query(cmd, line => line.Contains(id) && line.Contains("现在 "), joint.Name + "动作没有回应。", true);
                return ReadSettledAxis(joint);
            }, () => stopRequested, report);
        }

        private MoveResult MoveContinuously(Joint joint, AxisState initial, int target, Action<AxisState> report)
        {
            if (target < initial.Min || target > initial.Max)
                throw new InvalidOperationException(joint.Name + "的目标超出舵机行程。");
            if (stopRequested || initial.Position == target) return new MoveResult(initial, target);
            int result = -1;
            string command = "smove " + joint.Id + " " + target.ToString(CultureInfo.InvariantCulture);
            Query(command, line =>
            {
                var match = MoveFeedback.Match(line);
                if (!match.Success || int.Parse(match.Groups[2].Value, CultureInfo.InvariantCulture) != joint.Id)
                    return false;
                if (match.Groups[1].Value == "POS")
                {
                    int pos = int.Parse(match.Groups[4].Value, CultureInfo.InvariantCulture);
                    if (pos >= initial.Min && pos <= initial.Max) report(initial.AtPosition(pos));
                    return false;
                }
                result = int.Parse(match.Groups[3].Value, CultureInfo.InvariantCulture);
                return true;
            }, joint.Name + "动作状态没有回应。", true, 11000);
            return new MoveResult(ReadAxis(joint), target, MoveError(result));
        }

        private static string MoveError(int result)
        {
            switch (result)
            {
                case 0: return null;
                case 3: return "舵机仍在运动";
                case 4: return "舵机反馈中断";
                case 5: return "超过舵机行程";
                case 6: return "未到目标";
                case 8:
                case 11: return "负载过高";
                case 9: return "已停止";
                case 10:
                case 13: return "舵机温度过高";
                default: return "动作未完成";
            }
        }

        internal static MoveResult SeekTarget(Joint joint, AxisState axis, int target, Func<int, AxisState> nudge,
                                             Func<bool> stopped, Action<AxisState> report)
        {
            int stalled = 0;
            int bestError = Math.Abs(target - axis.Position);
            int delta = joint.Delta(axis, target);
            while (delta != 0 && !stopped())
            {
                axis = nudge(delta);
                report(axis);
                int error = Math.Abs(target - axis.Position);
                if (error <= joint.Tolerance) break;
                stalled = error < bestError ? 0 : stalled + 1;
                bestError = Math.Min(error, bestError);
                if (stalled >= 2) break;
                delta = joint.Delta(axis, target);
            }
            return new MoveResult(axis, target);
        }

        private AxisState ReadSettledAxis(Joint joint)
        {
            var timer = Stopwatch.StartNew();
            do
            {
                AxisState axis = ReadAxis(joint);
                if (!axis.Moving || stopRequested) return axis;
                System.Threading.Thread.Sleep(45);
            } while (timer.ElapsedMilliseconds < 1200);
            throw new InvalidOperationException(joint.Name + "仍在运动，已暂停调节。");
        }

        public void Stop()
        {
            stopRequested = true;
            lock (writeLock) port.Write("stop\r\n");
        }

        private void Query(string command, Func<string, bool> match, string failure,
                           bool motion = false, int timeout = 2200)
        {
            lock (writeLock)
            {
                if (motion && stopRequested) return;
                port.DiscardInBuffer();
                port.Write(command + "\r\n");
            }
            string last = null;
            var timer = Stopwatch.StartNew();
            while (timer.ElapsedMilliseconds < timeout)
            {
                string line;
                try { line = port.ReadLine().Trim(); }
                catch (TimeoutException) { continue; }
                if (match(line)) return;
                if (line.Contains("无应答") || line.Contains("未确认") || line.Contains("拒绝动作") ||
                    line.Contains("限位读不到") || line.Contains("位置无应答"))
                    throw new IOException(line);
                if (line.Length > 0) last = line;
            }
            if (motion && stopRequested) return;
            throw new IOException(last == null ? failure : failure + " " + last);
        }

        public void Dispose()
        {
            lock (writeLock) port.Dispose();
        }
    }
}
