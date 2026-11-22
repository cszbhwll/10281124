using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.IO.Ports;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using System.Windows.Forms;

namespace ArmRemote
{
    internal static class Program
    {
        [STAThread]
        public static void Main(string[] args)
        {
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new RemoteForm(
                args.Length >= 2 && args[0] == "--connect" ? args[1] : null,
                args.Length >= 3 && args[0] == "--connect" ? args[2] : null));
        }
    }

    internal sealed class RemoteForm : Form
    {
        private static readonly Color Surface = Color.FromArgb(244, 248, 252);
        private static readonly Color Ink = Color.FromArgb(25, 42, 62);
        private static readonly Color Muted = Color.FromArgb(68, 89, 112);
        private static readonly Color Accent = Color.FromArgb(21, 94, 117);

        private readonly ComboBox ports = new ComboBox();
        private readonly Button connect = MakeButton("连接", 90, Accent);
        private readonly Button refresh = MakeButton("读取位置", 100, Ink);
        private readonly Button stop = MakeButton("停止调节", 100, Color.FromArgb(156, 51, 51));
        private readonly Label status = MakeLabel("选择主控串口后连接", 10, Accent);
        private readonly ToolTip statusTip = new ToolTip();
        private readonly List<JointRow> rows = new List<JointRow>();
        private readonly Timer keyboardTimer = new Timer { Interval = 150 };
        private readonly string reportPath;
        private JointRow queuedRow;
        private ArmLink link;
        private bool busy, closing, moving, stopped, stopping;

        public RemoteForm(string preferredPort, string reportPath)
        {
            this.reportPath = reportPath;
            Text = "机械臂遥控";
            StartPosition = FormStartPosition.CenterScreen;
            ClientSize = new Size(820, 650);
            MinimumSize = new Size(760, 610);
            Font = new Font("Microsoft YaHei UI", 10);
            AutoScaleMode = AutoScaleMode.Font;
            BackColor = Surface;

            var layout = new TableLayoutPanel { Dock = DockStyle.Fill, Padding = new Padding(22, 16, 22, 16), RowCount = 8, ColumnCount = 1 };
            layout.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 52));
            layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 50));
            for (int i = 0; i < Joint.All.Length; i++) layout.RowStyles.Add(new RowStyle(SizeType.Percent, 20));
            layout.RowStyles.Add(new RowStyle(SizeType.Absolute, 35));
            Controls.Add(layout);

            var title = MakeLabel("机械臂遥控", 22, Ink);
            title.Font = new Font(title.Font, FontStyle.Bold);
            layout.Controls.Add(title, 0, 0);

            var toolbar = new FlowLayoutPanel { Dock = DockStyle.Fill, WrapContents = false, Margin = Padding.Empty };
            ports.DropDownStyle = ComboBoxStyle.DropDownList;
            ports.Width = 90;
            ports.Margin = new Padding(3, 7, 8, 0);
            ports.AccessibleName = "主控串口";
            ports.DropDown += delegate { UpdatePorts(null); };
            toolbar.Controls.Add(ports);
            toolbar.Controls.Add(connect);
            toolbar.Controls.Add(refresh);
            toolbar.Controls.Add(stop);
            status.Margin = new Padding(9, 7, 0, 0);
            status.Height = 31;
            status.AutoSize = false;
            status.Width = 355;
            status.AutoEllipsis = true;
            toolbar.Controls.Add(status);
            layout.Controls.Add(toolbar, 0, 1);

            for (int i = 0; i < Joint.All.Length; i++)
            {
                var row = new JointRow(Joint.All[i]);
                rows.Add(row);
                layout.Controls.Add(row.View, 0, i + 2);
                row.Slider.MouseDown += delegate(object sender, MouseEventArgs e)
                {
                    if (e.Button == MouseButtons.Left)
                    {
                        row.Dragging = true;
                        keyboardTimer.Stop();
                        queuedRow = null;
                    }
                };
                row.Slider.Scroll += delegate
                {
                    row.UpdateDisplay();
                    if (row.Dragging || busy || stopping) return;
                    queuedRow = row;
                    keyboardTimer.Stop();
                    keyboardTimer.Start();
                };
                row.Slider.MouseUp += delegate(object sender, MouseEventArgs e)
                {
                    if (e.Button != MouseButtons.Left) return;
                    row.Dragging = false;
                    MoveJoint(row);
                };
            }
            var hint = MakeLabel("滑块覆盖舵机的全部设定行程，松手后自动走向目标轴角。", 10, Muted);
            hint.AccessibleName = hint.Text;
            layout.Controls.Add(hint, 0, 7);

            keyboardTimer.Tick += delegate
            {
                keyboardTimer.Stop();
                JointRow row = queuedRow;
                queuedRow = null;
                if (row != null) MoveJoint(row);
            };
            connect.Click += delegate { ToggleConnection(); };
            refresh.Click += delegate { RefreshAxes(); };
            stop.Click += delegate { StopMove(); };
            FormClosing += delegate
            {
                closing = true;
                keyboardTimer.Stop();
                if (link != null)
                {
                    if (moving)
                    {
                        try { link.Stop(); }
                        catch (IOException) { }
                        catch (InvalidOperationException) { }
                        catch (TimeoutException) { }
                    }
                    link.Dispose();
                }
                statusTip.Dispose();
            };
            UpdatePorts(preferredPort);
            UpdateControls();
            if (preferredPort != null || ports.Items.Count == 1)
                Shown += delegate { ToggleConnection(); };
        }

        private void UpdatePorts(string preferred)
        {
            string selected = preferred ?? ports.SelectedItem as string;
            string[] names = SerialPort.GetPortNames().OrderBy(name => name).ToArray();
            ports.Items.Clear();
            ports.Items.AddRange(names);
            if (selected != null && ports.Items.Contains(selected)) ports.SelectedItem = selected;
            else if (ports.Items.Contains("COM8")) ports.SelectedItem = "COM8";
            else if (ports.Items.Count > 0) ports.SelectedIndex = 0;
        }

        private void SetStatus(string message, bool error = false)
        {
            status.ForeColor = error ? Color.Maroon : Accent;
            status.Text = message;
            status.AccessibleDescription = message;
            statusTip.SetToolTip(status, message);
        }

        private void UpdateControls()
        {
            bool blocked = busy || stopping;
            ports.Enabled = link == null && !blocked;
            connect.Enabled = !blocked;
            connect.Text = link == null ? "连接" : "断开";
            refresh.Enabled = link != null && !blocked;
            stop.Enabled = link != null && moving && !stopped;
            foreach (JointRow row in rows)
                row.Slider.Enabled = link != null && !blocked && row.State != null &&
                                     row.Slider.Minimum < row.Slider.Maximum;
        }

        private async void ToggleConnection()
        {
            if (busy || stopping) return;
            if (link != null)
            {
                link.Dispose();
                link = null;
                foreach (JointRow row in rows) row.SetState(null, false);
                SetStatus("已断开");
                UpdateControls();
                return;
            }
            if (ports.SelectedItem == null)
            {
                UpdatePorts(null);
                if (ports.SelectedItem == null)
                {
                    SetStatus("未检测到串口，请检查 USB 连接。", true);
                    return;
                }
            }

            string name = (string)ports.SelectedItem;
            var candidate = new ArmLink(name);
            busy = true;
            SetStatus("正在读取五个舵机的位置…");
            UpdateControls();
            try
            {
                AxisState[] states = await Task.Run(() =>
                {
                    candidate.Open();
                    return Joint.All.Select(candidate.ReadAxis).ToArray();
                });
                if (closing) { candidate.Dispose(); return; }
                link = candidate;
                ApplyFeedback(states);
                SetStatus(name + " 已连接 · " + (link.Continuous ? "五轴连续控制" : "五轴在线"));
                if (reportPath != null)
                {
                    try
                    {
                        File.WriteAllLines(reportPath,
                            states.Select(axis => "ID " + axis.Id + " pos=" + axis.Position), Encoding.UTF8);
                    }
                    catch (IOException) { }
                    catch (UnauthorizedAccessException) { }
                }
            }
            catch (Exception error)
            {
                candidate.Dispose();
                if (!closing)
                    SetStatus(error is UnauthorizedAccessException ? name + " 被占用，请关闭原串口终端。" : error.Message, true);
            }
            finally
            {
                busy = false;
                if (!closing) UpdateControls();
            }
        }

        private void ApplyFeedback(AxisState[] states)
        {
            for (int i = 0; i < rows.Count; i++) rows[i].SetState(states[i], true);
        }

        private async void RefreshAxes()
        {
            if (link == null || busy || stopping) return;
            ArmLink arm = link;
            busy = true;
            SetStatus("正在读取位置…");
            UpdateControls();
            try
            {
                AxisState[] states = await Task.Run(() => Joint.All.Select(arm.ReadAxis).ToArray());
                if (closing) return;
                ApplyFeedback(states);
                SetStatus("五轴位置已更新");
            }
            catch (Exception error)
            {
                if (!closing) SetStatus(error.Message, true);
            }
            finally
            {
                busy = false;
                if (!closing) UpdateControls();
            }
        }

        private async void MoveJoint(JointRow row)
        {
            if (link == null || row.State == null || busy || stopping || row.Slider.Value == row.State.Position) return;
            keyboardTimer.Stop();
            queuedRow = null;
            int target = row.Slider.Value;
            ArmLink arm = link;
            arm.BeginMove();
            busy = moving = true;
            stopped = false;
            SetStatus(row.Joint.Name + " 正在走向 " + row.Joint.Angle(target));
            UpdateControls();
            try
            {
                IProgress<AxisState> progress = new Progress<AxisState>(axis =>
                {
                    if (!closing && moving) row.SetState(axis, false);
                });
                MoveResult result = await Task.Run(() => arm.Move(row.Joint, target, progress.Report));
                if (closing) return;
                row.SetState(result.Actual, stopped);
                bool reached = result.Error == null && Math.Abs(result.Actual.Position - result.Target) <= row.Joint.Tolerance;
                SetStatus(stopped ? "已停止调节，位置已更新" :
                    row.Joint.Name + " " + (reached ? "已到位" : result.Error ?? "未到目标") + " · " +
                    "实测 " + row.Joint.Angle(result.Actual.Position), !stopped && !reached);
            }
            catch (Exception error)
            {
                if (closing) return;
                row.SetState(null, false);
                SetStatus(error.Message, true);
            }
            finally
            {
                busy = moving = false;
                if (!closing) UpdateControls();
            }
        }

        private async void StopMove()
        {
            if (link == null || !moving || stopped) return;
            stopped = true;
            stopping = true;
            ArmLink arm = link;
            SetStatus("正在停止调节…");
            UpdateControls();
            try { await Task.Run((Action)arm.Stop); }
            catch (Exception error) { if (!closing) SetStatus(error.Message, true); }
            finally
            {
                stopping = false;
                if (!closing) UpdateControls();
            }
        }

        private static Label MakeLabel(string text, float size, Color color)
        {
            return new Label
            {
                Text = text, ForeColor = color, Dock = DockStyle.Fill,
                Font = new Font("Microsoft YaHei UI", size), TextAlign = ContentAlignment.MiddleLeft,
            };
        }

        private static Button MakeButton(string text, int width, Color background)
        {
            var button = new Button
            {
                Text = text, Width = width, Height = 35, BackColor = background, ForeColor = Color.White,
                FlatStyle = FlatStyle.Flat, Margin = new Padding(0, 4, 8, 0),
                Font = new Font("Microsoft YaHei UI", 10),
            };
            button.FlatAppearance.BorderSize = 0;
            return button;
        }

        private sealed class JointRow
        {
            public readonly Joint Joint;
            public readonly TableLayoutPanel View;
            public readonly TrackBar Slider;
            private readonly Label readings, directions;
            public AxisState State { get; private set; }
            public bool Dragging;

            public JointRow(Joint joint)
            {
                Joint = joint;
                View = new TableLayoutPanel
                {
                    Dock = DockStyle.Fill, ColumnCount = 3, RowCount = 1, BackColor = Color.White,
                    Margin = new Padding(0, 2, 0, 5), Padding = new Padding(14, 5, 14, 5),
                };
                View.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 132));
                View.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
                View.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 156));
                var label = MakeLabel(joint.Name + "\nID " + joint.Id, 12, Ink);
                View.Controls.Add(label, 0, 0);
                var center = new TableLayoutPanel
                {
                    Dock = DockStyle.Fill, Margin = Padding.Empty, ColumnCount = 1, RowCount = 2,
                };
                center.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
                center.RowStyles.Add(new RowStyle(SizeType.Absolute, 20));
                Slider = new TrackBar
                {
                    Dock = DockStyle.Fill, Minimum = 0, Maximum = joint.Id <= 3 ? 4095 : 1023,
                    TickStyle = TickStyle.None, SmallChange = joint.Id <= 3 ? 4 : 1,
                    LargeChange = joint.Id <= 3 ? 20 : 5, AutoSize = false,
                    AccessibleName = joint.Name + "角度滑块", BackColor = Color.White,
                };
                center.Controls.Add(Slider, 0, 0);
                directions = MakeLabel("", 9, Muted);
                directions.TextAlign = ContentAlignment.MiddleCenter;
                center.Controls.Add(directions, 0, 1);
                View.Controls.Add(center, 1, 0);
                readings = MakeLabel("等待读取位置", 10, Ink);
                readings.Margin = new Padding(10, 0, 0, 0);
                View.Controls.Add(readings, 2, 0);
            }

            public void SetState(AxisState state, bool resetTarget)
            {
                int target = Slider.Value;
                State = state;
                if (state != null)
                {
                    Slider.Minimum = state.Min;
                    Slider.Maximum = state.Max;
                    Slider.Value = resetTarget ? state.Position : Math.Max(state.Min, Math.Min(state.Max, target));
                    directions.Text = (Joint.Id == 4 ? "张开  " : "") + Joint.Angle(state.Min) +
                                      "                                 " + Joint.Angle(state.Max) +
                                      (Joint.Id == 4 ? "  合拢" : "");
                }
                UpdateDisplay();
            }

            public void UpdateDisplay()
            {
                if (State == null) { readings.Text = "等待读取位置"; return; }
                readings.Text = "实测  " + Joint.Angle(State.Position) + "\n目标  " + Joint.Angle(Slider.Value);
            }
        }
    }
}
