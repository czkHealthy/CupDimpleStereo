using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Threading.Tasks;
using System.Windows.Forms;
using OpenCvSharp;
using HE = CupDimpleStereo.HandEyeCalibrator;
using Size = System.Drawing.Size;
using Point = System.Drawing.Point;

namespace CupDimpleStereo
{
    public partial class MainForm
    {
        private static readonly Color Ink = Color.FromArgb(23,43,65), Muted = Color.FromArgb(84,105,129),
            Paper = Color.FromArgb(237,242,247), Night = Color.FromArgb(15,29,46),
            Accent = Color.FromArgb(0,113,112), Mint = Color.FromArgb(219,245,240),
            Line = Color.FromArgb(215,225,234), Amber = Color.FromArgb(165,79,14);
        private readonly Font heading = new Font("Microsoft YaHei UI", 12, FontStyle.Bold);
        private readonly Font metric = new Font("Segoe UI Semibold", 15, FontStyle.Bold);
        private Panel[] pages, steps;
        private Button[] nav, stepNav;
        private Panel viewer, poseArea;
        private Label liveTitle, poseCount, resultTitle, info;
        private Label[] scores = new Label[3];
        private PictureBox archive;
        private ToolStrip toolbar;
        private ComboBox m_intrinsic, objective;
        private CheckBox validate;
        private const int HandEyePage = 2;
        private int m_pageIndex = -1;
        private bool IsHandEyePage { get { return m_pageIndex == HandEyePage; } }
        private bool ShowRectifiedPreview
        {
            get { return !IsHandEyePage && m_rectifyPreview.Checked && m_calib != null && m_calib.IsReady; }
        }
        private bool m_busy, m_poseLoadFailed;
        private ProgressBar progress;
        private readonly HashSet<HandEyePoseRecord> omitted = new HashSet<HandEyePoseRecord>();
        private bool fillingTable;
        private string Scene { get { return m_scene.SelectedIndex == 0 ? HE.CaseEyeInHand : HE.CaseEyeToHand; } }

        private static Panel Page()
        {
            return new Panel { Dock = DockStyle.Fill, AutoScroll = true, BackColor = Color.White, Padding = new Padding(16,10,16,12) };
        }

        private static Label Caption(string text, Color color)
        {
            return new Label { Text = text, ForeColor = color, Dock = DockStyle.Fill,
                TextAlign = ContentAlignment.MiddleLeft, AutoEllipsis = true, Margin = new Padding(4,0,4,0) };
        }

        private static Button ActionButton(string text, EventHandler handler)
        {
            Button b = new Button { Text = text, Dock = DockStyle.Fill, Margin = new Padding(3,4,3,4), Cursor = Cursors.Hand };
            b.Click += handler;
            StyleButton(b, false);
            return b;
        }

        private static void StyleButton(Button b, bool primary)
        {
            b.FlatStyle = FlatStyle.Flat;
            b.FlatAppearance.BorderSize = primary ? 0 : 1;
            b.FlatAppearance.BorderColor = Line;
            b.FlatAppearance.MouseOverBackColor = primary ? Color.FromArgb(1,137,131) : Mint;
            b.FlatAppearance.MouseDownBackColor = primary ? Accent : Line;
            b.ForeColor = primary ? Color.White : Ink;
            b.BackColor = primary ? Accent : Color.White;
            b.Cursor = Cursors.Hand;
        }

        private static void Polish(Control c)
        {
            if (c is Button) StyleButton((Button)c, false);
            if (c is ComboBox)
            {
                var box = (ComboBox)c;
                box.FlatStyle = FlatStyle.Flat;
                box.DrawMode = DrawMode.OwnerDrawFixed;
                box.ItemHeight = 23;
                box.DrawItem += delegate(object sender, DrawItemEventArgs e)
                {
                    int index = e.Index >= 0 ? e.Index : box.SelectedIndex;
                    bool selected = (e.State & DrawItemState.Selected) != 0;
                    using (var brush = new SolidBrush(selected ? Mint : Paper)) e.Graphics.FillRectangle(brush,e.Bounds);
                    if (index >= 0 && index < box.Items.Count)
                        TextRenderer.DrawText(e.Graphics, "  " + box.Items[index],box.Font,e.Bounds,selected ? Accent : Ink,
                            TextFormatFlags.Left | TextFormatFlags.VerticalCenter | TextFormatFlags.EndEllipsis);
                };
            }
            if (c is NumericUpDown)
            {
                var n = (NumericUpDown)c;
                n.BorderStyle = BorderStyle.FixedSingle;
                n.TextAlign = HorizontalAlignment.Center;
                n.Enter += delegate { n.BeginInvoke(new Action(delegate { n.Select(0, n.Text.Length); })); };
                n.MouseWheel += delegate(object sender, MouseEventArgs e) {
                    var evt = e as HandledMouseEventArgs;
                    if (evt != null) evt.Handled = true;
                };
            }
            if (c is DataGridView)
            {
                var g = (DataGridView)c;
                g.EnableHeadersVisualStyles = false;
                g.BorderStyle = BorderStyle.None;
                g.BackgroundColor = Color.White;
                g.CellBorderStyle = DataGridViewCellBorderStyle.SingleHorizontal;
                g.GridColor = Paper;
                g.ColumnHeadersBorderStyle = DataGridViewHeaderBorderStyle.None;
                g.ColumnHeadersDefaultCellStyle.BackColor = Paper;
                g.ColumnHeadersDefaultCellStyle.ForeColor = Muted;
                g.ColumnHeadersHeightSizeMode = DataGridViewColumnHeadersHeightSizeMode.DisableResizing;
                g.ColumnHeadersHeight = 32;
                g.RowTemplate.Height = 32;
                g.DefaultCellStyle.SelectionBackColor = Mint;
                g.DefaultCellStyle.SelectionForeColor = Accent;
                g.SelectionMode = DataGridViewSelectionMode.FullRowSelect;
                g.MultiSelect = false;
                return;
            }
            foreach (Control child in c.Controls) Polish(child);
        }

        private static TableLayoutPanel Strip(params Control[] controls)
        {
            var t = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = controls.Length,
                RowCount = 1, Margin = Padding.Empty };
            t.RowStyles.Add(new RowStyle(SizeType.Percent,100));
            for (int i = 0; i < controls.Length; i++)
            {
                t.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100f/controls.Length));
                controls[i].Dock = DockStyle.Fill;
                t.Controls.Add(controls[i],i,0);
            }
            return t;
        }

        private static TableLayoutPanel Stack(params int[] heights)
        {
            var t = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 1, RowCount = heights.Length, Margin = Padding.Empty };
            t.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));
            foreach (int h in heights) t.RowStyles.Add(h>0 ? new RowStyle(SizeType.Absolute,h) : new RowStyle(SizeType.Percent,100));
            return t;
        }

        private static void Switch(Panel[] panels, Button[] buttons, int index)
        {
            for (int i = 0; i < panels.Length; i++)
            {
                bool selected = i == index;
                panels[i].Visible = selected;
                buttons[i].BackColor = selected ? Mint : Color.White;
                buttons[i].ForeColor = selected ? Accent : Muted;
                buttons[i].FlatAppearance.BorderSize = 0;
            }
            panels[index].BringToFront();
        }

        private void BuildWorkspace(ToolStrip ts, StatusStrip ss)
        {
            toolbar = ts;
            ts.GripStyle = ToolStripGripStyle.Hidden;
            ts.RenderMode = ToolStripRenderMode.System;
            ts.BackColor = Color.White;
            ts.ForeColor = Ink;
            ts.Font = Font;
            ts.Padding = new Padding(12,6,8,6);
            foreach (ToolStripItem item in ts.Items) item.Padding = new Padding(6,5,6,5);
            ts.Items.Insert(0, new ToolStripLabel("  ◈   相机与手眼标定   ") { Font = heading, ForeColor = Accent });
            ss.BackColor = Color.White;
            ss.SizingGrip = false;
            ss.Padding = new Padding(16,5,16,5);
            m_lblStatus.Spring = true;
            m_lblStatus.TextAlign = ContentAlignment.MiddleLeft;
            m_lblStatus.ForeColor = Muted;
            ss.Items.Add(new ToolStripStatusLabel("目标   0.0001 mm    ·    需独立实测") { ForeColor = Amber });
            m_split.Padding = new Padding(12);
            m_split.SplitterWidth = 10;
            m_split.Panel1.Padding = new Padding(12,12,0,12);
            m_split.Panel2.Padding = new Padding(0,12,12,12);

            viewer = new Panel { Dock = DockStyle.Fill, BackColor = Night };
            m_picLeft = MakePictureBox(); m_picRight = MakePictureBox();
            archive = MakePictureBox();
            var preview = new TableLayoutPanel { Dock = DockStyle.Fill, RowCount = 2, ColumnCount = 1, BackColor = Night };
            preview.RowStyles.Add(new RowStyle(SizeType.Percent,50));
            preview.RowStyles.Add(new RowStyle(SizeType.Percent,50));
            preview.Controls.Add(m_picLeft,0,0); preview.Controls.Add(m_picRight,0,1);
            viewer.Controls.Add(preview);
            viewer.Controls.Add(archive);
            liveTitle = Caption("", Color.FromArgb(180,218,226));
            liveTitle.Dock = DockStyle.Top; liveTitle.Height = 38; liveTitle.Padding = new Padding(14,0,0,0);
            viewer.Controls.Add(liveTitle);
            foreach (PictureBox camera in new[] {m_picLeft,m_picRight,archive})
                camera.Paint += DrawEmpty;
            poseArea = BuildPoseTable();
            var stage = Stack(0, 310);
            stage.Controls.Add(viewer,0,0);
            stage.Controls.Add(poseArea,0,1);
            m_split.Panel1.Controls.Add(stage);

            pages = new[] { BuildCameraTab(), BuildCalibTab(), BuildHandEyeTab(), BuildLogTab() };
            var host = new Panel { Dock = DockStyle.Fill, BackColor = Color.White };
            string[] titles = { "设备", "相机标定", "手眼标定", "日志" };
            nav = new Button[pages.Length];
            for (int i = 0; i < pages.Length; i++)
            {
                int idx = i;
                host.Controls.Add(pages[i]);
                nav[i] = ActionButton(titles[i], delegate { SelectPage(idx); });
            }
            var rail = Strip(nav); rail.BackColor = Color.White;
            progress = new ProgressBar { Dock = DockStyle.Fill, Visible = false, Margin = Padding.Empty };
            var right = Stack(50, 5, 0);
            right.Controls.Add(rail,0,0); right.Controls.Add(progress,0,1); right.Controls.Add(host,0,2);
            m_split.Panel2.Controls.Add(right);
            Polish(m_split);
            foreach (var b in new[] {m_btnHeSolve,m_btnHeCapture,m_btnApplyParam,m_btnStereo,m_btnHeVerify,m_btnVerifyPixels}) StyleButton(b,true);
            RefreshVerificationPage();
            Switch(steps, stepNav, 0);
        }

        private void SelectPage(int index)
        {
            m_pageIndex = index;
            Switch(pages, nav, index);
            poseArea.Visible = IsHandEyePage;
            ((TableLayoutPanel)poseArea.Parent).RowStyles[1].Height = IsHandEyePage ? Math.Max(220,Math.Min(350,ClientSize.Height*0.37f)) : 0;
            ArrangePreview();
        }

        private void ArrangePreview()
        {
            bool single = IsHandEyePage;
            m_rectifyPreview.Available = !single;
            bool ready = m_calib != null && m_calib.IsReady;
            m_rectifyPreview.Enabled = ready;
            if (!ready) m_rectifyPreview.Checked = false;
            bool left = m_cmbHandEyeCam.SelectedIndex == 0;
            var t = (TableLayoutPanel)m_picLeft.Parent;
            t.RowStyles[0].Height = single ? (left ? 100 : 0) : 50;
            t.RowStyles[1].Height = single ? (left ? 0 : 100) : 50;
            m_picLeft.Visible = !single || left; m_picRight.Visible = !single || !left;
            archive.Visible = single && !GetHandEyeCam().Opened && m_lstHePoses.CurrentRow != null;
            t.Visible = !archive.Visible;
            liveTitle.Text = single ? (left ? "L    /    左相机" : "R    /    右相机") + "     ·     原始画面"
                : "L    /    左相机     +     R    /    右相机     ·     " + (ShowRectifiedPreview ? "双目校正" : "原始画面");
            if (single && !GetHandEyeCam().Opened) ReviewPose();
        }

        private void DrawEmpty(object sender, PaintEventArgs e)
        {
            var p = (PictureBox)sender;
            if (p.Image != null) return;
            int x = p.Width/2, y = p.Height/2;
            using (var pen = new Pen(Color.FromArgb(24,45,65)))
            {
                for (int i = x%32; i < p.Width; i += 32) e.Graphics.DrawLine(pen,i,0,i,p.Height);
                for (int j = y%32; j < p.Height; j += 32) e.Graphics.DrawLine(pen,0,j,p.Width,j);
                pen.Color = Color.FromArgb(74,159,161); pen.Width = 2;
                foreach (int a in new[] {-1,1}) foreach (int b in new[] {-1,1})
                {
                    e.Graphics.DrawLine(pen,x+24*a,y-17+18*b,x+14*a,y-17+18*b);
                    e.Graphics.DrawLine(pen,x+24*a,y-17+18*b,x+24*a,y-17+9*b);
                }
                e.Graphics.DrawEllipse(pen,x-8,y-25,16,16);
            }
            string hint = p == archive ? "这条记录没有匹配的图像" : (p == m_picLeft ? "左相机" : "右相机") + "    ·    等待画面";
            TextRenderer.DrawText(e.Graphics,hint,Font,new Rectangle(0,y+13,p.Width,26),Color.LightSteelBlue,
                TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter);
        }

        private Panel BuildPoseTable()
        {
            var area = new Panel { Dock = DockStyle.Fill, Margin = new Padding(0,10,0,0), BackColor = Color.White, Padding = new Padding(12,6,12,8) };
            m_lstHePoses = new DataGridView { Dock = DockStyle.Fill, ReadOnly = true, RowHeadersVisible = false,
                AllowUserToAddRows = false, AllowUserToDeleteRows = false, AllowUserToResizeRows = false,
                AutoSizeColumnsMode = DataGridViewAutoSizeColumnsMode.Fill };
            foreach (var name in new[] { "#", "采集时间", "相机", "角点", "链偏差 mm", "留一 mm" })
            {
                int i = m_lstHePoses.Columns.Add(name, name);
                var col = m_lstHePoses.Columns[i];
                col.SortMode = DataGridViewColumnSortMode.NotSortable;
                col.FillWeight = new[] { 44,98,54,68,119,116 }[i];
            }
            m_lstHePoses.ReadOnly = false;
            foreach (DataGridViewColumn column in m_lstHePoses.Columns) column.ReadOnly = true;
            m_lstHePoses.Columns.Add(new DataGridViewCheckBoxColumn { HeaderText = "使用", FillWeight = 50,
                SortMode = DataGridViewColumnSortMode.NotSortable, ReadOnly = false });
            m_lstHePoses.CurrentCellDirtyStateChanged += delegate
            {
                if (m_lstHePoses.IsCurrentCellDirty) m_lstHePoses.CommitEdit(DataGridViewDataErrorContexts.Commit);
            };
            m_lstHePoses.CellValueChanged += delegate(object sender, DataGridViewCellEventArgs e)
            {
                if (fillingTable || e.ColumnIndex != 6 || e.RowIndex < 0 || e.RowIndex >= m_hePoses.Count) return;
                var p = m_hePoses[e.RowIndex];
                if (Convert.ToBoolean(m_lstHePoses.Rows[e.RowIndex].Cells[6].Value)) omitted.Remove(p);
                else omitted.Add(p);
                largestHoldout = 0;
                foreach (DataGridViewRow row in m_lstHePoses.Rows)
                {
                    row.Cells[4].Value = row.Cells[5].Value = "—";
                    row.Cells[5].Style = new DataGridViewCellStyle();
                    if (m_hePoses[row.Index].BoardFound)
                        row.DefaultCellStyle.ForeColor = Active(m_hePoses[row.Index]) ? Ink : Color.Gray;
                }
                UpdateCount();
                Notice("本次参与记录已变化，当前变换未更新。取消勾选不会删除原始记录");
            };
            m_lstHePoses.CellPainting += DrawErrorBar;
            m_lstHePoses.CurrentCellChanged += delegate { if (IsHandEyePage && archive.Visible) ReviewPose(); };
            m_btnHeDelete = ActionButton("删除选中", OnHeDelete);
            m_btnHeClear = ActionButton("清空记录", OnHeClear);
            poseCount = Caption("位姿记录", Ink);
            var commands = Strip(m_btnHeDelete,m_btnHeClear);
            commands.Dock = DockStyle.Right; commands.Width = 186;
            var topBar = new Panel { Dock = DockStyle.Top, Height = 42 };
            topBar.Controls.Add(poseCount); topBar.Controls.Add(commands);
            area.Controls.Add(m_lstHePoses); area.Controls.Add(topBar);
            return area;
        }

        private double largestHoldout;
        private void DrawErrorBar(object sender, DataGridViewCellPaintingEventArgs e)
        {
            if (e.RowIndex < 0 || e.ColumnIndex != 5 || largestHoldout <= 0) return;
            double value;
            if (!double.TryParse(Convert.ToString(e.Value), out value)) return;
            e.PaintBackground(e.ClipBounds,true);
            var rect = e.CellBounds;
            int length = Math.Max(1,(int)((rect.Width-12)*value/largestHoldout));
            using (var brush = new SolidBrush(value >= largestHoldout-0.0000005 ? Amber : Color.FromArgb(104,184,180)))
                e.Graphics.FillRectangle(brush,rect.X+3,rect.Bottom-4,length,2);
            e.PaintContent(e.ClipBounds);
            e.Handled = true;
        }

        private void ReviewPose()
        {
            var row = m_lstHePoses.CurrentRow;
            if (row == null || row.Index >= m_hePoses.Count) return;
            var rec = m_hePoses[row.Index];
            liveTitle.Text = string.Format("回看   #{0:00}   /   {1:HH:mm:ss}   /   {2}   ·   XYZ   {3:F4}   {4:F4}   {5:F4}",
                row.Index+1,rec.Time,rec.CamIdx == 0 ? "左" : "右",rec.Tfb[0],rec.Tfb[1],rec.Tfb[2]);
            if (archive.Image != null) { archive.Image.Dispose(); archive.Image = null; }
            string dir = Path.Combine(BaseDir,"HandEyeImages");
            if (!Directory.Exists(dir) || (rec.Scene != "" && rec.ImageFile == "")) return;
            try
            {
                bool legacy = rec.ImageFile == "";
                var files = legacy ? Directory.GetFiles(dir,"he_*_" + rec.Time.ToString("HHmmss") + ".bmp")
                    : new[] { Path.Combine(dir,Path.GetFileName(rec.ImageFile)) };
                foreach (var path in files)
                {
                    if (!File.Exists(path) || (legacy && File.GetLastWriteTime(path).Date != rec.Time.Date)) continue;
                    using (var src = new Bitmap(path))
                    {
                        int width = Math.Min(1280,src.Width);
                        var image = new Bitmap(src, width, width*src.Height/src.Width);
                        using (var g = Graphics.FromImage(image))
                        {
                            float scale = (float)width/src.Width;
                            g.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.AntiAlias;
                            if (rec.Corners != null)
                                foreach (var c in rec.Corners) g.FillEllipse(Brushes.Aquamarine,c.X*scale-3,c.Y*scale-3,6,6);
                        }
                        archive.Image = image;
                    }
                    break;
                }
            }
            catch (Exception ex) { Log("图像回看失败 " + ex.Message); }
        }

        // 保留原生下拉列表、键盘选择和辅助功能，仅绘制收起状态的外观。
        private sealed class Selector : ComboBox
        {
            public Selector()
            {
                DropDownStyle = ComboBoxStyle.DropDownList;
                SetStyle(ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer |
                    ControlStyles.AllPaintingInWmPaint | ControlStyles.ResizeRedraw, true);
                Cursor = Cursors.Hand;
                SelectedIndexChanged += delegate { Invalidate(); };
                GotFocus += delegate { Invalidate(); };
                LostFocus += delegate { Invalidate(); };
            }
            protected override void OnPaint(PaintEventArgs e)
            {
                int mid = Height/2;
                e.Graphics.Clear(Paper);
                using (var pen = new Pen(Focused ? Accent : Line))
                {
                    e.Graphics.DrawRectangle(pen,0,0,Width-1,Height-1);
                    pen.Color = Muted; pen.Width = 1.5f;
                    e.Graphics.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.AntiAlias;
                    e.Graphics.DrawLines(pen,new[] {new Point(Width-21,mid-2),new Point(Width-16,mid+3),new Point(Width-11,mid-2)});
                }
                TextRenderer.DrawText(e.Graphics,Text,Font,new Rectangle(8,0,Math.Max(0,Width-31),Height),
                    Enabled ? Ink : Muted, TextFormatFlags.VerticalCenter | TextFormatFlags.SingleLine | TextFormatFlags.EndEllipsis);
            }
        }

        private static ComboBox Choice(int index, params string[] values)
        {
            var box = new Selector();
            box.Items.AddRange(values); box.SelectedIndex = index;
            return box;
        }

        private static TableLayoutPanel FormGrid(Panel page)
        {
            var t = new TableLayoutPanel { Dock = DockStyle.Top, AutoSize = true, ColumnCount = 2 };
            t.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,106));
            t.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));
            page.Controls.Add(t);
            return t;
        }

        private static void Full(TableLayoutPanel t, Control control, int height)
        {
            int i = t.RowCount++;
            t.RowStyles.Add(new RowStyle(SizeType.Absolute,height));
            control.Dock = DockStyle.Fill;
            t.Controls.Add(control,0,i);
            t.SetColumnSpan(control,2);
        }

        private static NumericUpDown LengthInput() { return MakeNumeric(-9999,9999,0.01m,6); }
        private static NumericUpDown AngleInput() { return MakeNumeric(-180,180,0.01m,6); }
        private static NumericUpDown PixelInput() { return MakeNumeric(0,100000,0.01m,6); }

        private static void Triple(TableLayoutPanel t, string name, NumericUpDown a, NumericUpDown b, NumericUpDown c)
        {
            Full(t, Caption(name,Muted),26);
            Full(t, Strip(a,b,c),34);
        }

        private TableLayoutPanel verifyGrid;
        private Label verifyRoute, verifyCoordinates;
        private Button pixelMode, pointMode;
        private Control verifyModes, verifyPose, verifyPixels, verifyPoint, verifySelection;
        private bool preferPixels = true;
        private int pointCamera;
        private readonly decimal[,] cameraInputs = new decimal[2,3];

        // Collapse the absolute row too, otherwise the scroll area still includes hidden inputs.
        private void AddVerifyBlock(Control block, int height)
        {
            Full(verifyGrid,block,height);
            block.Tag = height;
        }

        private void ShowVerifyBlock(Control block, bool show)
        {
            block.Visible = show;
            verifyGrid.RowStyles[verifyGrid.GetRow(block)].Height = show ? (int)block.Tag : 0;
        }

        private void BuildVerificationPage(Panel page)
        {
            verifyGrid = FormGrid(page);
            Full(verifyGrid,verifyRoute=Caption("",Accent),32);
            pixelMode = ActionButton("双目像素",delegate { SetVerificationMode(true); });
            pointMode = ActionButton("相机 XYZ",delegate { SetVerificationMode(false); });
            AddVerifyBlock(verifyModes=Strip(pixelMode,pointMode),42);

            var pose = Stack(26,34,26,34,42);
            pose.Controls.Add(Caption("拍照时的末端位置    X  /  Y  /  Z    ·    mm",Muted),0,0);
            pose.Controls.Add(Strip(m_numVerifyPoseX=LengthInput(),m_numVerifyPoseY=LengthInput(),m_numVerifyPoseZ=LengthInput()),0,1);
            pose.Controls.Add(Caption("末端姿态    A  /  B  /  C    ·    °",Muted),0,2);
            pose.Controls.Add(Strip(m_numVerifyPoseA=AngleInput(),m_numVerifyPoseB=AngleInput(),m_numVerifyPoseC=AngleInput()),0,3);
            pose.Controls.Add(m_btnVerifyReadPose=ActionButton("读取当前末端位姿（SDK）",OnVerifyReadPose),0,4);
            AddVerifyBlock(verifyPose=pose,162);

            var pixels = Stack(28,34);
            pixels.Controls.Add(Strip(Caption("左图    U  /  V    ·    px",Muted),
                Caption("右图    U  /  V    ·    原图不旋转",Muted)),0,0);
            pixels.Controls.Add(Strip(m_numVerifyPixelLx=PixelInput(),m_numVerifyPixelLy=PixelInput(),
                m_numVerifyPixelRx=PixelInput(),m_numVerifyPixelRy=PixelInput()),0,1);
            AddVerifyBlock(verifyPixels=pixels,62);

            var point = Stack(28,34);
            point.Controls.Add(verifyCoordinates=Caption("",Muted),0,0);
            point.Controls.Add(Strip(m_numVfyX=LengthInput(),m_numVfyY=LengthInput(),m_numVfyZ=LengthInput()),0,1);
            AddVerifyBlock(verifyPoint=point,62);
            AddVerifyBlock(m_btnVerifyPixels=ActionButton("像素 → 基座",OnVerifyPixels),46);
            AddVerifyBlock(m_btnHeVerify=ActionButton("相机 XYZ → 基座",OnHeVerify),46);
            m_lblHeVerify = Caption("等待验证",Accent);
            m_lblHeVerify.BackColor = Mint;
            m_lblHeVerify.Padding = new Padding(10,0,8,0);
            Full(verifyGrid,m_lblHeVerify,58);
            AddVerifyBlock(verifySelection=Strip(ActionButton("按实测 XYZ 筛选组合",OnSelectTarget),
                ActionButton("记住像素与位姿",OnRememberTarget)),44);
            AddVerifyBlock(restorePool=ActionButton("恢复上次筛选前的勾选",OnRestorePool),40);
            Full(verifyGrid,ActionButton("独立参考点 CSV…",OnReference),42);
        }

        private void SetVerificationMode(bool pixels)
        {
            if (preferPixels == pixels) return;
            preferPixels = pixels;
            RefreshVerificationPage();
        }

        private void RefreshVerificationPage()
        {
            bool moving = Scene == HE.CaseEyeInHand;
            int cameraIndex = m_cmbHandEyeCam.SelectedIndex;
            if (cameraIndex < 0) return;
            if (cameraIndex != pointCamera)
            {
                // Xc/Yc/Zc are local to each camera. Never relabel a left point as a right point.
                var inputs = new[] {m_numVfyX,m_numVfyY,m_numVfyZ};
                for (int i=0; i<inputs.Length; i++)
                {
                    cameraInputs[pointCamera,i] = inputs[i].Value;
                    inputs[i].Value = cameraInputs[cameraIndex,i];
                }
                pointCamera = cameraIndex;
            }
            bool left = cameraIndex == 0;
            bool allowPixels = left && HasStereoParameters();
            bool pixels = allowPixels && preferPixels;
            string camera = left ? "左相机" : "右相机";
            verifyGrid.SuspendLayout();
            verifyRoute.Text = camera + (moving ? "  →  末端  →  基座    ·    与采集使用同一末端坐标系" : "  →  基座    ·    固定相机");
            verifyCoordinates.Text = camera + "坐标    Xc  /  Yc  /  Zc    ·    mm";
            ShowVerifyBlock(verifyModes, allowPixels);
            StyleButton(pixelMode,pixels);
            StyleButton(pointMode,!pixels);
            ShowVerifyBlock(verifyPose,moving);
            ShowVerifyBlock(verifyPixels,pixels);
            ShowVerifyBlock(verifyPoint,!pixels);
            ShowVerifyBlock(m_btnVerifyPixels,pixels);
            ShowVerifyBlock(m_btnHeVerify,!pixels);
            ShowVerifyBlock(verifySelection,moving && pixels);
            ShowVerifyBlock(restorePool,moving && pixels && previousPool!=null);
            m_lblHeVerify.Text = "等待验证";
            verifyGrid.ResumeLayout(true);
            steps[2].AutoScrollPosition = Point.Empty;
        }

        private Panel BuildHandEyeTab()
        {
            var page = Page();
            page.AutoScroll = false;
            var layout = Stack(42,72,48,0,52,38);
            page.Controls.Add(layout);
            m_scene = Choice(0,"眼在手   ·   臂端相机","眼在手外   ·   固定相机");
            m_cmbHandEyeCam = Choice(0,"左相机","右相机");
            layout.Controls.Add(Strip(m_scene,m_cmbHandEyeCam),0,0);
            var cards = new Panel[3];
            for (int i = 0; i < 3; i++)
            {
                var card = cards[i] = new Panel { BackColor = i==2 ? Mint : Paper, Padding = new Padding(10,5,5,4) };
                var label = Caption(new[] {"链 RMS   /   mm","整板 RMS   /   mm","留一 RMS   /   mm"}[i], Muted);
                label.Dock = DockStyle.Top; label.Height = 23;
                scores[i] = Caption("—", i==2 ? Accent : Ink);
                scores[i].Font = metric;
                card.Controls.Add(scores[i]); card.Controls.Add(label);
            }
            layout.Controls.Add(Strip(cards),0,1);
            var content = new Panel { Dock = DockStyle.Fill };
            layout.Controls.Add(content,0,3);
            steps = new[] {Page(),Page(),Page(),Page()};
            stepNav = new Button[steps.Length];
            for (int i = 0; i < steps.Length; i++)
            {
                int idx = i;
                stepNav[i] = ActionButton(new[] {"位姿采集","求解分析","变换验证","连接设置"}[i],
                    delegate { Switch(steps,stepNav,idx); });
                steps[i].Padding = new Padding(0,4,0,0);
                content.Controls.Add(steps[i]);
            }
            layout.Controls.Add(Strip(stepNav),0,2);
            m_btnHeSolve = ActionButton("求解手眼变换",OnHeSolve);
            m_btnHeSave = ActionButton("保存结果",OnHeSaveFile);
            m_btnHeLoad = ActionButton("重新加载",delegate { LoadHandEyeFromFile(); });
            layout.Controls.Add(Strip(m_btnHeSolve,m_btnHeSave,m_btnHeLoad),0,4);
            info = Caption("", Muted);
            layout.Controls.Add(info,0,5);

            var t = FormGrid(steps[0]);
            m_intrinsic = Choice(0, "当前标定页内参","单目文件   /   mono.yml");
            AddRow(t,"手眼内参",m_intrinsic);
            Triple(t,"末端位置    X   /   Y   /   Z      ·      mm",m_numHeX=LengthInput(),m_numHeY=LengthInput(),m_numHeZ=LengthInput());
            Triple(t,"动轴角度    A   /   B   /   C      ·      °",m_numHeA=AngleInput(),m_numHeB=AngleInput(),m_numHeC=AngleInput());
            m_btnHeReadPose = ActionButton("读取 XYZABC",OnHeReadPose);
            m_btnHeCapture = ActionButton("采集并记录此位姿",OnHeCapture);
            Full(t,Strip(m_btnHeReadPose,m_btnHeCapture),50);
            m_chkHeSaveImg = new CheckBox { Text = "保存原图到 HandEyeImages", Checked = true };
            Full(t,m_chkHeSaveImg,36);
            Full(t,Caption("保持静止再采集。棋盘参数取自相机标定页，建议覆盖不同距离和旋转轴。点击左表可在相机关闭时回看。",Muted),58);

            t = FormGrid(steps[1]);
            m_cmbHeMethod = Choice(HE.MethodAuto,"TSAI","PARK","HORAUD","ANDREFF","DANIILIDIS","自动比较 5 种初值");
            objective = Choice(1,"整板三维一致性   ·   mm","联合重投影   ·   px","仅闭式求解");
            AddRow(t,"初值算法",m_cmbHeMethod);
            AddRow(t,"优化目标",objective);
            validate = new CheckBox { Text = "逐一留出验证   ·   至少 5 条带板参数的有效记录", Checked = true };
            Full(t,validate,38);
            resultTitle = Caption("手眼变换",Accent);
            Full(t,resultTitle,32);
            m_lblHeStatus = Caption("",Ink);
            Full(t,m_lblHeStatus,100);
            Full(t,Caption("链 RMS 衡量板原点的离散程度。留一 RMS 衡量未参与拟合的整板位置偏差，两者均不能证明绝对精度。",Muted),58);

            BuildVerificationPage(steps[2]);

            t = FormGrid(steps[3]);
            m_txtRobotHost = new TextBox();
            m_numRobotPort = MakeNumeric(1,65535,1,0);
            AddRow(t,"控制器 IP",m_txtRobotHost);
            AddRow(t,"端口",m_numRobotPort);
            m_chkRobotUseTool = new CheckBox { Text = "读取工具坐标系 E1（关闭时使用 E0 法兰）" };
            Full(t,m_chkRobotUseTool,38);
            Triple(t,"工具偏移    X   /   Y   /   Z   ·   mm",m_numRobotToolX=LengthInput(),m_numRobotToolY=LengthInput(),m_numRobotToolZ=LengthInput());
            Triple(t,"工具偏移    A   /   B   /   C   ·   °",m_numRobotToolA=AngleInput(),m_numRobotToolB=AngleInput(),m_numRobotToolC=AngleInput());
            string[] digits = {"0 位","1 位","2 位","3 位","4 位","5 位","6 位"};
            m_cmbHeDecTrans = Choice(6,digits);
            m_cmbHeDecRot = Choice(6,digits);
            m_cmbHeDecTrans.SelectedIndexChanged += delegate { SetHeDecimals(); };
            m_cmbHeDecRot.SelectedIndexChanged += delegate { SetHeDecimals(); };
            AddRow(t,"位置显示",m_cmbHeDecTrans);
            AddRow(t,"角度显示",m_cmbHeDecRot);
            Full(t,Caption("小数位只控制显示。采集保留输入值，不额外取整。",Muted),40);
            foreach (var n in new[] {m_numVerifyPoseX,m_numVerifyPoseY,m_numVerifyPoseZ,m_numVerifyPoseA,m_numVerifyPoseB,m_numVerifyPoseC,
                m_numVfyX,m_numVfyY,m_numVfyZ,m_numVerifyPixelLx,m_numVerifyPixelLy,m_numVerifyPixelRx,m_numVerifyPixelRy})
                n.ValueChanged += delegate { m_lblHeVerify.Text = "等待验证"; };
            m_scene.SelectedIndexChanged += delegate { RefreshVerificationPage(); RefreshPoses(); UpdateHeStatus(); };
            m_cmbHandEyeCam.SelectedIndexChanged += delegate { RefreshVerificationPage(); RefreshPoses(); UpdateHeStatus(); ArrangePreview(); };
            m_intrinsic.SelectedIndexChanged += delegate { RefreshPoses(); UpdateHeStatus(); };
            return page;
        }

        private void BeginWork(string message)
        {
            m_busy = true;
            m_uiTimer.Stop();
            toolbar.Enabled = false;
            m_split.Panel2.Enabled = false;
            m_lstHePoses.Enabled = false;
            m_btnHeClear.Enabled = m_btnHeDelete.Enabled = false;
            progress.Style = ProgressBarStyle.Marquee;
            progress.Visible = true;
            SetStatus(message);
        }

        private void EndWork()
        {
            m_busy = false;
            toolbar.Enabled = true;
            m_split.Panel2.Enabled = true;
            m_lstHePoses.Enabled = true;
            m_btnHeClear.Enabled = m_btnHeDelete.Enabled = m_hePoses.Count > 0;
            progress.Visible = false;
            progress.Style = ProgressBarStyle.Blocks;
            m_uiTimer.Start();
        }

        private void Notice(string text)
        {
            info.Text = text;
            Log(text);
            SetStatus(text);
        }

        private string EndFrame()
        {
            if (!m_chkRobotUseTool.Checked) return "E0";
            return string.Format(CultureInfo.InvariantCulture,"E1 {0:G29} {1:G29} {2:G29} {3:G29} {4:G29} {5:G29}",
                m_numRobotToolX.Value,m_numRobotToolY.Value,m_numRobotToolZ.Value,
                m_numRobotToolA.Value,m_numRobotToolB.Value,m_numRobotToolC.Value);
        }

        private void RefreshPoses()
        {
            largestHoldout = 0;
            m_lstHePoses.Rows.Clear();
            fillingTable = true;
            foreach (var p in m_hePoses)
            {
                bool active = Active(p);

                int i = m_lstHePoses.Rows.Count;
                m_lstHePoses.Rows.Add(i+1,p.Time.ToString("HH:mm:ss"),p.CamIdx == 0 ? "左" : "右",
                    !p.BoardFound ? "未找到" : p.Corners == null ? "旧版" : p.Corners.Length.ToString(),"—","—",active);
                var row = m_lstHePoses.Rows[i];
                row.Cells[6].ReadOnly = !Eligible(p);
                row.Cells[6].ToolTipText = Eligible(p) ? "本次求解使用，重启后还原" : "其他相机、其他场景或未找到标定板";
                if (!active) row.DefaultCellStyle.ForeColor = p.BoardFound ? Color.Gray : Amber;
                row.Cells[1].ToolTipText = string.Format("{0:yyyy-MM-dd HH:mm:ss}  XYZ  {1:F6}  {2:F6}  {3:F6}  {4}",p.Time,p.Tfb[0],p.Tfb[1],p.Tfb[2],p.Frame);
            }
            fillingTable = false;
            UpdateCount();
            m_btnHeClear.Enabled = !m_busy && m_hePoses.Count > 0;
            m_btnHeDelete.Enabled = !m_busy && m_hePoses.Count > 0;
            if (IsHandEyePage) ArrangePreview();
        }

        private void UpdateCount()
        {
            poseCount.Text = string.Format("位姿记录    {0} 参与    /    {1} 总计",m_hePoses.FindAll(Active).Count,m_hePoses.Count);
        }

        private bool Active(HandEyePoseRecord p) { return Eligible(p) && !omitted.Contains(p); }

        private bool Eligible(HandEyePoseRecord p)
        {
            return p.BoardFound && p.CamIdx == m_cmbHandEyeCam.SelectedIndex && (p.Scene == "" || p.Scene == Scene);
        }

        private StereoCalibData HandEyeModel()
        {
            if (m_intrinsic.SelectedIndex == 0) return m_calib;
            var data = StereoCalibrator.LoadMono(MonoCalibPath);
            if (data == null) throw new InvalidDataException("未找到单目内参，请切换为当前标定页内参");
            return data;
        }

        private async void OnHeCapture(object sender, EventArgs e)
        {
            if (m_poseLoadFailed) { Notice("位姿文件读取失败，为保护数据未写入"); return; }
            var cam = GetHandEyeCam();
            if (!cam.Opened) { Notice("请先在设备页打开采集相机"); return; }
            BeginWork("正在取帧并检测棋盘角点…");
            StereoCalibData data = null;
            try
            {
                data = HandEyeModel();
                int idx = m_cmbHandEyeCam.SelectedIndex;
                Mat k = data == null ? null : (idx == 0 ? data.K1 : data.K2);
                Mat d = data == null ? null : (idx == 0 ? data.D1 : data.D2);
                if (k == null || k.Empty()) throw new InvalidDataException("请先完成所选相机的单目标定");
                var rec = new HandEyePoseRecord { CamIdx = idx, Scene = Scene, Serial = cam.Serial, Frame = EndFrame(),
                    BoardCols = (int)m_numBoardCols.Value, BoardRows = (int)m_numBoardRows.Value, SquareMm = (double)m_numBoardSquare.Value,
                    Tfb = new[] {(double)m_numHeX.Value,(double)m_numHeY.Value,(double)m_numHeZ.Value} };
                HE.EulerToR((double)m_numHeA.Value,(double)m_numHeB.Value,(double)m_numHeC.Value,rec.Rfb);
                uint before = cam.LastFrameNum;
                if (cam.TriggerEnabled && m_cam.TriggerSoftware(cam) != 0)
                    throw new IOException("软触发失败，未记录");
                if (!await Task.Run(() => cam.WaitNewFrame(before,2000)))
                    throw new IOException("等待新帧超时，未记录");
                using (var mat = cam.GetMat())
                {
                    if (mat == null || mat.Empty()) throw new IOException("图像为空");
                    if (mat.Width != data.ImageSize.Width || mat.Height != data.ImageSize.Height)
                        throw new InvalidDataException("图像分辨率与内参不一致");
                    rec.ImageFile = m_chkHeSaveImg.Checked ? "he_" + rec.Time.ToString("yyyyMMdd_fff_HHmmss") + ".bmp" : "";
                    string filename = m_chkHeSaveImg.Checked ? Path.Combine(HandEyeImageDir,rec.ImageFile) : null;
                    await Task.Run(delegate {
                        Mat gray = FrameConverter.ToGray(mat);
                        try { rec.BoardFound = HE.BoardPoseInCamera(gray,rec.BoardCols,rec.BoardRows,rec.SquareMm,k,d,out rec.Rbc,out rec.Tbc,out rec.Corners); }
                        finally { if (gray != mat && gray != null) gray.Dispose(); }
                        if (filename != null && !Cv2.ImWrite(filename,mat)) throw new IOException("图像保存失败");
                    });
                    var next = new List<HandEyePoseRecord>(m_hePoses) {rec};
                    HE.SaveRecords(HandEyePosesPath,next);
                    m_hePoses = next;
                    foreach (var p in next) if (p.Scene == "") omitted.Add(p);
                    RefreshPoses();
                    m_lstHePoses.CurrentCell = m_lstHePoses.Rows[next.Count-1].Cells[0];
                    Notice(rec.BoardFound ? "已保存位姿 #" + next.Count + "，共 " + rec.Corners.Length + " 个角点" : "未找到棋盘，已记录但不参与求解");
                }
            }
            catch (Exception ex) { Notice("采集失败  " + ex.Message); }
            finally { if (data != null && data != m_calib) data.Dispose(); EndWork(); }
        }

        private void OnHeDelete(object sender, EventArgs e)
        {
            var row = m_lstHePoses.CurrentRow;
            if (row != null) RemoveRecords(row.Index);
        }

        private void OnHeClear(object sender, EventArgs e) { RemoveRecords(-1); }

        private void RemoveRecords(int index)
        {
            if (MessageBox.Show(this,(index < 0 ? "清空全部相机与场景的位姿记录" : "删除记录 #" + (index+1)) + "？原图将保留。",
                "位姿管理",MessageBoxButtons.OKCancel,MessageBoxIcon.Question,MessageBoxDefaultButton.Button2) != DialogResult.OK) return;
            var next = new List<HandEyePoseRecord>(m_hePoses);
            if (index < 0) next.Clear(); else next.RemoveAt(index);
            try
            {
                HE.SaveRecords(HandEyePosesPath,next);
                if (index < 0) omitted.Clear(); else omitted.Remove(m_hePoses[index]);
                m_hePoses = next;
                RefreshPoses();
                Notice("记录已更新，现有变换未重新求解");
            }
            catch (Exception ex) { Notice("记录保存失败  " + ex.Message); }
        }

        private async void OnHeSolve(object sender, EventArgs e)
        {
            m_lstHePoses.EndEdit();
            var valid = m_hePoses.FindAll(Active);
            string scene = Scene;
            int idx = m_cmbHandEyeCam.SelectedIndex;
            int method = m_cmbHeMethod.SelectedIndex;
            bool check = validate.Checked;
            var mode = (HE.Objective)objective.SelectedIndex;
            if (valid.Exists(p => p.Scene == "") && valid.Exists(p => p.Scene != ""))
            {
                Notice("新旧批次的场景或工具无法核对，请在表中只勾选同一批记录");
                return;
            }
            if (valid.Count < 4) { Notice("有效位姿不足，至少需要 4 个"); return; }
            BeginWork("正在求解手眼变换…");
            StereoCalibData data = null;
            try
            {
                RefreshPoses();
                data = HandEyeModel();
                Mat k = data == null ? null : (idx == 0 ? data.K1 : data.K2);
                Mat d = data == null ? null : (idx == 0 ? data.D1 : data.D2);
                if ((k == null || k.Empty()) && mode != HE.Objective.Closed)
                    throw new InvalidDataException("缺少所选相机内参，请在位姿采集页切换内参来源");
                string source = m_intrinsic.SelectedIndex == 1 ? "mono" : "current";
                var update = new Progress<int>(n => { if (m_busy) SetStatus("留一验证    " + n + " / " + valid.Count); });
                var run = await Task.Run(() => HE.Evaluate(scene,valid,k,d,method,mode,check,update));
                run.Result.Source = source + " / " + mode;
                m_handEye[scene] = run.Result;
                Log(run.Report);
                double worst = -1;
                int worstId = -1;
                for (int i = 0; i < valid.Count; i++)
                {
                    int j = m_hePoses.IndexOf(valid[i]);
                    var row = m_lstHePoses.Rows[j];
                    row.Cells[4].Value = FormatMetric(run.Residuals[i]);
                    if (run.Holdout.Count == 0) continue;
                    row.Cells[5].Value = FormatMetric(run.Holdout[i]);
                    if (run.Holdout[i] > worst) { worst = run.Holdout[i]; worstId = j; }
                }
                if (worstId >= 0)
                {
                    largestHoldout = worst;
                    var row = m_lstHePoses.Rows[worstId];
                    row.Cells[5].Style.ForeColor = Amber;
                    row.Cells[5].Style.BackColor = Color.FromArgb(255,242,221);
                    m_lstHePoses.CurrentCell = row.Cells[0];
                }
                UpdateHeStatus();
                Switch(steps,stepNav,1);
                Log(resultTitle.Text + "  " + m_lblHeStatus.Text);
                string note = worstId >= 0 ? "最大留一偏差  #" + (worstId+1) + "   " + FormatMetric(worst) + " mm" :
                    (check ? "未完成留一验证，请查看日志" : "未启用留一验证");
                Notice("已在内存应用，尚未保存   ·   " + note);
            }
            catch (Exception ex) { Notice("求解失败  " + ex.Message); }
            finally { if (data != null && data != m_calib) data.Dispose(); EndWork(); }
        }

        private static string FormatMetric(double x)
        {
            return x < 0 ? "—" : x.ToString("F6");
        }

        private void UpdateHeStatus()
        {
            m_lblHeVerify.Text = "等待验证";
            HandEyeResult r;
            bool known = m_handEye.TryGetValue(Scene,out r) && r.Valid;
            bool ok = known && (r.Camera < 0 || r.Camera == m_cmbHandEyeCam.SelectedIndex);
            m_btnHeSave.Enabled = ok;
            scores[0].Text = ok ? FormatMetric(r.ResidualMm) : "—";
            scores[1].Text = ok ? FormatMetric(r.GridRms) : "—";
            scores[2].Text = ok ? FormatMetric(r.HoldoutRms) : "—";
            resultTitle.Text = "当前变换";
            info.Text = m_poseLoadFailed ? "位姿文件读取失败，已保护原文件" :
                m_hePoses.Exists(p => p.Scene == "") ? "旧记录未标注场景和工具，请核对安装方式与末端坐标系" : "等待采集或求解";
            if (!ok)
            {
                m_lblHeStatus.Text = known ? "已有结果属于另一台相机" : "尚未求解";
                return;
            }
            double a,b,c;
            HE.RToEuler(r.R,out a,out b,out c);
            resultTitle.Text = (r.Camera == -1 ? "历史结果 · 相机未标注" : r.Camera == 0 ? "左相机" : "右相机")
                + "   /   " + (r.Frame == "" ? "末端未标注" : r.Frame.Split(' ')[0]) + "   /   " + r.Source.Replace("mono /", "单目文件 /").Replace("current","标定页").Replace("Pixels","重投影").Replace("Space","三维").Replace("Closed","闭式");
            m_lblHeStatus.Text = string.Format("XYZ   {0:F6}    {1:F6}    {2:F6}  mm\r\nABC   {3:F6}    {4:F6}    {5:F6}  °\r\n最大角差   {6} °       重投影   {7} px",
                r.T[0],r.T[1],r.T[2],a,b,c,FormatMetric(r.MaxAngleDeg),FormatMetric(r.ReprojectionRmsPx));
        }

        private void OnHeSaveFile(object sender, EventArgs e)
        {
            try
            {
                HE.SaveAll(HandEyePath,new List<HandEyeResult>(m_handEye.Values).ToArray());
                Notice("手眼结果已保存   ·   " + HandEyePath);
            }
            catch (Exception ex) { Notice("保存失败  " + ex.Message); }
        }

        private void LoadHandEyeFromFile()
        {
            var a = HE.Load(HandEyePath,HE.CaseEyeInHand);
            var b = HE.Load(HandEyePath,HE.CaseEyeToHand);
            if (a == null && b == null) { Notice("没有可加载的手眼结果"); return; }
            m_handEye.Clear();
            if (a != null) m_handEye.Add(a.CaseType,a);
            if (b != null) m_handEye.Add(b.CaseType,b);
            RefreshPoses();
            UpdateHeStatus();
            Notice("已载入 " + m_handEye.Count + " 组手眼结果");
        }

        private async void OnReference(object sender, EventArgs e)
        {
            HandEyeResult he;
            if (!m_handEye.TryGetValue(Scene,out he) || !m_btnHeSave.Enabled)
            { m_lblHeVerify.Text = "请先求解当前相机的手眼变换"; return; }
            using (var dialog = new OpenFileDialog { Filter = "独立参考点 (*.csv)|*.csv" })
            {
                if (dialog.ShowDialog(this) != DialogResult.OK) return;
                string path = dialog.FileName;
                BeginWork("正在计算参考点误差…");
                try { m_lblHeVerify.Text = await Task.Run(() => HE.CheckReference(he,path)); Log(m_lblHeVerify.Text); }
                catch (Exception ex) { m_lblHeVerify.Text = ex.Message; }
                finally { EndWork(); SetStatus("独立参考点验证结束"); }
            }
        }

        private void RestoreImageCounts()
        {
            string dir = Path.Combine(BaseDir,m_cfg.CalibImageDir);
            m_calibLCount = m_calibRCount = m_calibPairCount = 0;
            UpdateCalibCount();
            if (!Directory.Exists(dir)) return;
            string[] files;
            try { files = Directory.GetFiles(dir,"calib*.bmp"); }
            catch (Exception ex) { Log("读取标定图目录失败  " + ex.Message); return; }
            foreach (string file in files)
            {
                string[] parts = Path.GetFileNameWithoutExtension(file).Split('_');
                int id;
                if (parts.Length != 2 || !int.TryParse(parts[1],out id)) continue;
                if (parts[0]=="calibL") m_calibLCount = Math.Max(m_calibLCount,id);
                if (parts[0]=="calibR") m_calibRCount = Math.Max(m_calibRCount,id);
                if (parts[0]=="calibPairL" || parts[0]=="calibPairR") m_calibPairCount = Math.Max(m_calibPairCount,id);
            }
            UpdateCalibCount();
        }
    }
}
