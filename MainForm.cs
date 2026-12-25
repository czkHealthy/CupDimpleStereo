using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Threading.Tasks;
using System.Windows.Forms;
using OpenCvSharp;
using Point = OpenCvSharp.Point;
using Size = OpenCvSharp.Size;

namespace CupDimpleStereo
{
    /// <summary>
    /// 相机采集、单目标定、双目标定与手眼标定。
    /// </summary>
    public partial class MainForm : Form
    {
        private AppConfig m_cfg;
        private CameraManager m_cam = new CameraManager();
        private StereoCalibData m_calib = null;
        private System.Windows.Forms.Timer m_uiTimer;

        // 工具栏
        private ToolStripButton m_rectifyPreview;
        private ToolStripStatusLabel m_lblStatus;

        // 显示
        private PictureBox m_picLeft, m_picRight;

        // 相机参数页
        private ListBox m_lstDevices;
        private ComboBox m_cmbLeft, m_cmbRight;
        private NumericUpDown m_numExposure, m_numGain;
        private Button m_btnApplyParam;
        private CheckBox m_chkContinuous;
        private CheckBox m_chkLeftOnly;
        private CheckBox m_chkAutoExp;
        private CheckBox m_chkKeepColor;

        // 标定页
        private NumericUpDown m_numBoardCols, m_numBoardRows, m_numBoardSquare;
        private Button m_btnCapL, m_btnCapR, m_btnCapPair, m_btnClearCalib;
        private Label m_lblCalibCount;
        private Button m_btnMonoL, m_btnMonoR, m_btnStereo, m_btnSaveCalib, m_btnLoadCalib, m_btnSaveMonoCalib, m_btnLoadMonoCalib;
        private Button m_btnExportRect, m_btnTriangulate, m_btnVisionNpz;
        private NumericUpDown m_numTriLx, m_numTriLy, m_numTriRx, m_numTriRy;
        private Label m_lblTri;
        private Label m_lblCalibStatus;

        // 日志
        private TextBox m_txtLog;

        // 主分割容器(OnLoad 时定右侧面板宽度)
        private SplitContainer m_split;

        // 手眼标定页
        private ComboBox m_scene;
        private ComboBox m_cmbHandEyeCam;
        private ComboBox m_cmbHeMethod, m_cmbHeDecTrans, m_cmbHeDecRot;
        private CheckBox m_chkHeSaveImg;
        private NumericUpDown m_numHeX, m_numHeY, m_numHeZ, m_numHeA, m_numHeB, m_numHeC;
        private TextBox m_txtRobotHost;
        private NumericUpDown m_numRobotPort;
        private CheckBox m_chkRobotUseTool;
        private NumericUpDown m_numRobotToolX, m_numRobotToolY, m_numRobotToolZ;
        private NumericUpDown m_numRobotToolA, m_numRobotToolB, m_numRobotToolC;
        private DataGridView m_lstHePoses;
        private Button m_btnHeReadPose, m_btnHeCapture, m_btnHeDelete, m_btnHeClear, m_btnHeSolve, m_btnHeSave, m_btnHeLoad, m_btnHeVerify;
        private Button m_btnVerifyReadPose, m_btnVerifyPixels;
        private Label m_lblHeStatus, m_lblHeVerify;
        private NumericUpDown m_numVerifyPoseX, m_numVerifyPoseY, m_numVerifyPoseZ, m_numVerifyPoseA, m_numVerifyPoseB, m_numVerifyPoseC;
        private NumericUpDown m_numVfyX, m_numVfyY, m_numVfyZ;
        private NumericUpDown m_numVerifyPixelLx, m_numVerifyPixelLy, m_numVerifyPixelRx, m_numVerifyPixelRy;
        private Dictionary<string, HandEyeResult> m_handEye = new Dictionary<string, HandEyeResult>();
        private List<HandEyePoseRecord> m_hePoses = new List<HandEyePoseRecord>();


        // 标定图计数
        private int m_calibLCount = 0, m_calibRCount = 0, m_calibPairCount = 0;

        // 无帧告警(打开相机后 5 秒仍未收到帧则提示)
        private DateTime m_openTime = DateTime.MinValue;
        private bool m_warnedNoFrame = false;
        // 有帧但转换失败告警(每种情况只提示一次)
        private bool m_warnedConvL = false;
        private bool m_warnedConvR = false;
        // 画面接近全黑告警
        private bool m_warnedDarkL = false;
        private bool m_warnedDarkR = false;

        public MainForm() : this(true) { }

        internal MainForm(bool initializeSdk)
        {
            Text = "相机与手眼标定";
            Font = new Font("Microsoft YaHei UI", 9.5f);
            BackColor = Paper;
            ForeColor = Ink;
            StartPosition = FormStartPosition.CenterScreen;
            AutoScaleMode = AutoScaleMode.None;
            DoubleBuffered = true;
            Width = 1440;
            Height = 920;
            MinimumSize = new System.Drawing.Size(1100, 700);
            BuildUi();

            m_uiTimer = new System.Windows.Forms.Timer();
            m_uiTimer.Interval = 100; // 预览 10Hz
            m_uiTimer.Tick += OnUiTimer;

            m_cfg = AppConfig.Load(ConfigPath);
            SyncConfigToControls();

            if (initializeSdk)
            {
                int nRet = m_cam.Initialize();
                Log(string.Format("SDK 初始化: {0}", nRet == 0 ? "OK" : string.Format("0x{0:x8}", nRet)));
                EnumDevices();
            }

            // 自动加载标定
            if (File.Exists(CalibPath))
            {
                try { m_calib = StereoCalibrator.Load(CalibPath); }
                catch (Exception ex) { Log(ex.Message); }
                Log(m_calib != null ? "标定已加载: " + CalibPath : "标定文件加载失败: " + CalibPath);
                UpdateCalibStatus();
            }

            // 无完整双目标定时，回退加载单目内参供手眼标定使用。
            if (m_calib == null && File.Exists(MonoCalibPath))
            {
                try { m_calib = StereoCalibrator.LoadMono(MonoCalibPath); }
                catch (Exception ex) { Log(ex.Message); }
                Log(m_calib != null ? "单目内参已加载: " + MonoCalibPath : "单目内参加载失败: " + MonoCalibPath);
                UpdateCalibStatus();
            }

            // 自动加载手眼标定
            if (File.Exists(HandEyePath))
            {
                LoadHandEyeFromFile();
            }

            // 自动加载手眼位姿记录(含角点,可断点续采/重新求解)
            if (File.Exists(HandEyePosesPath))
            {
                List<HandEyePoseRecord> recs = HandEyeCalibrator.LoadRecords(HandEyePosesPath);
                if (recs != null)
                {
                    m_hePoses.AddRange(recs);
                    Log("已恢复 " + recs.Count + " 条手眼记录");
                }
                else { m_poseLoadFailed = true; Log("位姿文件读取失败，已保护原文件"); }
            }
            m_intrinsic.Items[1] = "单目文件   /   " + m_cfg.MonoCalibFile;
            if (File.Exists(MonoCalibPath)) m_intrinsic.SelectedIndex = 1;
            if (m_hePoses.Exists(p => p.Scene != ""))
                foreach (var p in m_hePoses) if (p.Scene == "") omitted.Add(p);
            if (m_hePoses.Count > 0)
            {
                m_cmbHandEyeCam.SelectedIndex = m_hePoses[m_hePoses.Count-1].CamIdx == 1 ? 1 : 0;
                m_scene.SelectedIndex = m_hePoses[m_hePoses.Count-1].Scene == HandEyeCalibrator.CaseEyeToHand ? 1 : 0;
            }
            RefreshPoses();
            UpdateHeStatus();
            SelectPage(m_hePoses.Count > 0 ? HandEyePage : 0);
            RestoreImageCounts();
            Shown += delegate { ArrangePreview(); };
            m_uiTimer.Start();
            Log("就绪    ·    " + (m_hePoses.Count > 0 ? "已恢复位姿，可离线复算" : "枚举设备 → 打开相机 → 相机标定"));
        }

        private string BaseDir
        {
            get { return AppDomain.CurrentDomain.BaseDirectory; }
        }
        private string ConfigPath
        {
            get { return Path.Combine(BaseDir, "config.xml"); }
        }
        private string CalibPath
        {
            get { return Path.Combine(BaseDir, m_cfg.CalibFile); }
        }
        private string MonoCalibPath
        {
            get { return Path.Combine(BaseDir, m_cfg.MonoCalibFile); }
        }
        private string CalibImageDir
        {
            get
            {
                string dir = Path.Combine(BaseDir, m_cfg.CalibImageDir);
                if (!Directory.Exists(dir))
                {
                    Directory.CreateDirectory(dir);
                }
                return dir;
            }
        }
        private string RectifiedImageDir
        {
            get
            {
                string dir = Path.Combine(BaseDir, "RectifiedImages");
                if (!Directory.Exists(dir))
                {
                    Directory.CreateDirectory(dir);
                }
                return dir;
            }
        }

        #region UI 构建

        private void BuildUi()
        {
            // ---- 工具栏 ----
            ToolStrip ts = new ToolStrip();
            ts.Dock = DockStyle.Top;
            AddToolButton(ts, "枚举设备", OnEnum);
            AddToolButton(ts, "打开相机", OnOpen);
            AddToolButton(ts, "关闭相机", OnClose);
            m_rectifyPreview = AddToolButton(ts, "双目校正预览", delegate { ArrangePreview(); });
            m_rectifyPreview.Margin = new Padding(20, 1, 0, 2);
            m_rectifyPreview.CheckOnClick = true;
            m_rectifyPreview.ToolTipText = "仅切换预览画面，标定采集始终保存原图";
            Controls.Add(ts);

            // ---- 状态栏 ----
            StatusStrip ss = new StatusStrip();
            m_lblStatus = new ToolStripStatusLabel("未打开相机");
            ss.Items.Add(m_lblStatus);
            Controls.Add(ss);

            // ---- 主区:左(图像) 右(面板) ----
            m_split = new SplitContainer();
            m_split.Dock = DockStyle.Fill;
            m_split.FixedPanel = FixedPanel.Panel2;
            m_split.SplitterWidth = 6;

            BuildWorkspace(ts, ss);
            Controls.Add(m_split);
            m_split.BringToFront();
        }

        private static ToolStripButton AddToolButton(ToolStrip ts, string text, EventHandler onClick)
        {
            ToolStripButton b = new ToolStripButton(text);
            b.DisplayStyle = ToolStripItemDisplayStyle.Text;
            b.Click += onClick;
            ts.Items.Add(b);
            return b;
        }

        private static PictureBox MakePictureBox()
        {
            PictureBox pic = new PictureBox();
            pic.Dock = DockStyle.Fill;
            pic.SizeMode = PictureBoxSizeMode.Zoom;
            pic.BorderStyle = BorderStyle.None;
            pic.BackColor = Night;
            pic.Margin = new Padding(4);
            return pic;
        }

        // 参数行布局:label(左) + 控件(右)
        private static void AddRow(TableLayoutPanel t, string label, Control c)
        {
            int row = t.RowCount;
            t.RowCount = row + 1;
            t.RowStyles.Add(new RowStyle(SizeType.Absolute, 38));
            if (label.Length > 0) t.Controls.Add(Caption(label,Muted), 0, row);
            c.Dock = DockStyle.Fill;
            c.Margin = new Padding(3, 4, 3, 4);
            if (label.Length == 0)
            {
                t.Controls.Add(c, 0, row);
                t.SetColumnSpan(c, 2);
            }
            else t.Controls.Add(c, 1, row);
        }

        private Panel BuildCameraTab()
        {
            Panel page = Page();
            page.AutoScroll = true;

            TableLayoutPanel t = new TableLayoutPanel();
            t.Dock = DockStyle.Top;
            t.AutoSize = true;
            t.ColumnCount = 2;
            t.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 110));
            t.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));

            // 设备列表(固定高度行)
            m_lstDevices = new ListBox();
            m_lstDevices.Dock = DockStyle.Fill;
            m_lstDevices.Margin = new Padding(3);
            AddRow(t, "设备列表", m_lstDevices);
            t.RowStyles[t.RowCount - 1] = new RowStyle(SizeType.Absolute, 110);

            m_cmbLeft = new Selector();
            m_cmbLeft.DropDownStyle = ComboBoxStyle.DropDownList;
            m_cmbRight = new Selector();
            m_cmbRight.DropDownStyle = ComboBoxStyle.DropDownList;
            AddRow(t, "左相机", m_cmbLeft);
            AddRow(t, "右相机", m_cmbRight);

            m_chkLeftOnly = new CheckBox();
            m_chkLeftOnly.Text = "仅打开左相机(单相机调试)";
            m_chkLeftOnly.Checked = false;
            AddRow(t, "", m_chkLeftOnly);

            m_chkKeepColor = new CheckBox();
            m_chkKeepColor.Text = "保持彩色画面（重新打开相机生效）";
            m_chkKeepColor.Checked = false;
            AddRow(t, "", m_chkKeepColor);

            m_numExposure = MakeNumeric(10, 200000, 100, 0);
            m_numGain = MakeNumeric(0, 40, 0.1m, 1);
            AddRow(t, "曝光(us)", m_numExposure);
            AddRow(t, "增益(dB)", m_numGain);

            m_btnApplyParam = new Button();
            m_btnApplyParam.Text = "应用曝光/增益";
            m_btnApplyParam.Click += OnApplyParam;
            AddRow(t, "", m_btnApplyParam);

            m_chkContinuous = new CheckBox();
            m_chkContinuous.Text = "连续采集（关闭时使用软触发）";
            m_chkContinuous.Checked = false;
            m_chkContinuous.CheckedChanged += OnContinuousChanged;
            AddRow(t, "", m_chkContinuous);

            m_chkAutoExp = new CheckBox();
            m_chkAutoExp.Text = "自动曝光（标定时建议固定曝光）";
            m_chkAutoExp.Checked = false;
            m_chkAutoExp.CheckedChanged += OnAutoExpChanged;
            AddRow(t, "", m_chkAutoExp);

            Button btnTestPattern = new Button();
            btnTestPattern.Text = "显示测试图(诊断显示链路)";
            btnTestPattern.Click += OnShowTestPattern;
            AddRow(t, "", btnTestPattern);

            page.Controls.Add(t);
            return page;
        }

        private Panel BuildCalibTab()
        {
            Panel page = Page();

            TableLayoutPanel t = new TableLayoutPanel();
            t.Dock = DockStyle.Top;
            t.AutoSize = true;
            t.ColumnCount = 2;
            t.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, 110));
            t.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));

            m_numBoardCols = MakeNumeric(3, 30, 1, 0);
            m_numBoardRows = MakeNumeric(3, 30, 1, 0);
            m_numBoardSquare = MakeNumeric(1, 100, 0.01m, 6);
            AddRow(t, "棋盘格列(内角)", m_numBoardCols);
            AddRow(t, "棋盘格行(内角)", m_numBoardRows);
            AddRow(t, "方格尺寸(mm)", m_numBoardSquare);

            Full(t, Caption("01     图像采集",Accent),40);
            m_btnCapL = ActionButton("采集左图",delegate { CaptureCalibImage(true,false); });
            m_btnCapR = ActionButton("采集右图",delegate { CaptureCalibImage(false,true); });
            m_btnCapPair = ActionButton("采集双目对",delegate { CaptureCalibImage(true,true); });
            Full(t, Strip(m_btnCapL,m_btnCapR,m_btnCapPair),46);
            m_lblCalibCount = Caption("",Ink);
            m_btnClearCalib = ActionButton("清空标定图",OnClearCalib);
            Full(t, Strip(m_lblCalibCount,m_btnClearCalib),44);
            Full(t, Caption("02     相机标定",Accent),40);
            m_btnMonoL = ActionButton("左相机单目标定",delegate { CalibMono(true); });
            m_btnMonoR = ActionButton("右相机单目标定",delegate { CalibMono(false); });
            m_btnStereo = ActionButton("双目标定  ·  生成 Q 矩阵",delegate { CalibStereo(); });
            Full(t, Strip(m_btnMonoL,m_btnMonoR),46);
            Full(t, m_btnStereo,46);
            m_lblCalibStatus = Caption("未加载标定文件",Muted);
            Full(t, m_lblCalibStatus,44);
            Full(t, Caption("03     参数文件",Accent),36);
            m_btnSaveCalib = ActionButton("保存双目标定",delegate { SaveCalib(); });
            m_btnLoadCalib = ActionButton("加载双目标定",delegate { LoadCalib(); });
            m_btnSaveMonoCalib = ActionButton("保存单目内参",delegate { SaveMonoCalib(); });
            m_btnLoadMonoCalib = ActionButton("加载单目内参",delegate { LoadMonoCalib(); });
            Full(t, Strip(m_btnSaveMonoCalib,m_btnLoadMonoCalib),44);
            Full(t, Strip(m_btnSaveCalib,m_btnLoadCalib),44);
            m_btnExportRect = ActionButton("导出校正图（保存到 RectifiedImages）", OnExportRectified);
            Full(t, m_btnExportRect, 44);
            m_btnVisionNpz = ActionButton("导出视觉 NPZ（stereo_*.npz）", OnExportVisionNpz);
            Full(t, m_btnVisionNpz, 44);
            Full(t, Caption("04     点三角化（原始图 → 原始左相机坐标）", Accent), 40);
            m_numTriLx = MakeNumeric(-10000, 100000, 1, 3);
            m_numTriLy = MakeNumeric(-10000, 100000, 1, 3);
            m_numTriRx = MakeNumeric(-10000, 100000, 1, 3);
            m_numTriRy = MakeNumeric(-10000, 100000, 1, 3);
            AddRow(t, "左图像素 X / Y", Strip(m_numTriLx, m_numTriLy));
            AddRow(t, "右图像素 X / Y", Strip(m_numTriRx, m_numTriRy));
            m_btnTriangulate = ActionButton("三角化到左相机", OnTriangulate);
            Full(t, m_btnTriangulate, 44);
            m_lblTri = Caption("等待输入左右像素；输出单位为 mm", Muted);
            Full(t, m_lblTri, 58);
            Full(t, Caption("输入左右原始图像上的同一像素点，使用完整 K/D/R/T 三角化，不依赖 Q 或校正图。", Muted), 58);
            Full(t, Caption("建议每侧至少 12 张单图、12 对同步图。让棋盘覆盖视野的不同区域，并改变倾斜方向。",Muted),58);
            page.Controls.Add(t);
            return page;
        }

        private Panel BuildLogTab()
        {
            Panel page = Page();
            m_txtLog = new TextBox();
            m_txtLog.Dock = DockStyle.Fill;
            m_txtLog.Multiline = true;
            m_txtLog.ReadOnly = true;
            m_txtLog.ScrollBars = ScrollBars.Vertical;
            m_txtLog.BackColor = Color.White;
            page.Controls.Add(m_txtLog);
            return page;
        }

        private static NumericUpDown MakeNumeric(decimal min, decimal max, decimal inc, int decimals)
        {
            NumericUpDown n = new NumericUpDown();
            n.Minimum = min;
            n.Maximum = max;
            n.Increment = inc;
            n.DecimalPlaces = decimals;
            return n;
        }

        #endregion

        #region 日志与显示

        private void Log(string msg)
        {
            string line = string.Format("[{0:HH:mm:ss}] {1}", DateTime.Now, msg);
            if (m_txtLog != null)
            {
                m_txtLog.AppendText(line + "\r\n");
            }
            SetStatus(msg.Split('\n')[0].Trim());
            System.Diagnostics.Trace.WriteLine(line);
        }

        private void SetStatus(string msg)
        {
            if (m_lblStatus != null)
            {
                m_lblStatus.Text = msg;
            }
        }

        private void ShowMat(PictureBox pic, Mat mat)
        {
            if (mat == null)
            {
                return;
            }
            Bitmap bmp = FrameConverter.ToBitmap(mat);
            if (bmp == null)
            {
                return;
            }
            Image old = pic.Image;
            pic.Image = bmp;
            if (old != null)
            {
                old.Dispose();
            }
        }

        #endregion

        #region 相机操作

        private void EnumDevices()
        {
            int nRet = m_cam.EnumDevices();
            if (nRet != 0)
            {
                Log(string.Format("枚举设备失败: 0x{0:x8}", nRet));
                return;
            }
            m_lstDevices.Items.Clear();
            m_cmbLeft.Items.Clear();
            m_cmbRight.Items.Clear();
            for (int i = 0; i < m_cam.DeviceList.Count; i++)
            {
                CameraDevInfo d = m_cam.DeviceList[i];
                m_lstDevices.Items.Add(string.Format("[{0}] {1}  SN:{2}  {3}", i, d.Model, d.Serial, d.Address));
                m_cmbLeft.Items.Add("设备" + i);
                m_cmbRight.Items.Add("设备" + i);
            }
            Log(string.Format("枚举到 {0} 台设备", m_cam.DeviceList.Count));

            // 按配置序列号预选
            if (m_cmbLeft.Items.Count > 0) m_cmbLeft.SelectedIndex = 0;
            if (m_cmbRight.Items.Count > 1) m_cmbRight.SelectedIndex = 1;
            else if (m_cmbRight.Items.Count > 0) m_cmbRight.SelectedIndex = 0;
            for (int i = 0; i < m_cam.DeviceList.Count; i++)
            {
                if (m_cam.DeviceList[i].Serial == m_cfg.LeftSerial) m_cmbLeft.SelectedIndex = i;
                if (m_cam.DeviceList[i].Serial == m_cfg.RightSerial) m_cmbRight.SelectedIndex = i;
            }
        }

        private void OnEnum(object sender, EventArgs e)
        {
            EnumDevices();
        }

        private void OnOpen(object sender, EventArgs e)
        {
            bool leftOnly = m_chkLeftOnly.Checked;
            if (m_cmbLeft.SelectedIndex < 0)
            {
                Log("请先枚举设备并选择左相机");
                return;
            }
            if (!leftOnly && m_cmbRight.SelectedIndex < 0)
            {
                Log("请先枚举设备并选择右相机(或勾选\"仅打开左相机\")");
                return;
            }
            if (!leftOnly && m_cmbLeft.SelectedIndex == m_cmbRight.SelectedIndex)
            {
                Log("左右相机不能选择同一台设备");
                return;
            }
            // 先关闭已打开的设备,重新按当前选择打开
            m_cam.CloseAll();

            bool forceMono = !m_chkKeepColor.Checked;
            int nRet = m_cam.Open(m_cam.Left, m_cmbLeft.SelectedIndex, forceMono);
            if (nRet != 0)
            {
                Log(string.Format("左相机打开失败: 0x{0:x8}", nRet));
                return;
            }
            if (!leftOnly)
            {
                nRet = m_cam.Open(m_cam.Right, m_cmbRight.SelectedIndex, forceMono);
                if (nRet != 0)
                {
                    m_cam.Close(m_cam.Left);
                    Log(string.Format("右相机打开失败: 0x{0:x8}", nRet));
                    return;
                }
            }

            m_cfg.LeftSerial = m_cam.Left.Serial;
            m_cfg.RightSerial = leftOnly ? m_cfg.RightSerial : m_cam.Right.Serial;
            Log(string.Format("左相机已打开: {0} SN:{1} ({2})",
                m_cam.Left.Model, m_cam.Left.Serial, m_cam.Left.TriggerEnabled ? "软触发" : "连续模式"));
            if (!leftOnly)
            {
                Log(string.Format("右相机已打开: {0} SN:{1} ({2})",
                    m_cam.Right.Model, m_cam.Right.Serial, m_cam.Right.TriggerEnabled ? "软触发" : "连续模式"));
            }
            else
            {
                Log("单相机模式:仅打开左相机(可进行单目和手眼标定)");
            }
            SetStatus(leftOnly ? "左相机已打开(单相机模式)" : "左右相机已打开");
            m_openTime = DateTime.Now;
            m_warnedNoFrame = false;
            m_warnedConvL = false;
            m_warnedConvR = false;
            m_warnedDarkL = false;
            m_warnedDarkR = false;
            // ch: 读取相机当前曝光/增益显示到界面,不覆盖相机已有参数(避免把 MVS 里调好的参数冲掉)
            if (m_cam.Left.Opened)
            {
                float exp = m_cam.GetExposure(m_cam.Left);
                float gain = m_cam.GetGain(m_cam.Left);
                if (exp >= 0)
                {
                    m_numExposure.Value = ClampNum(m_numExposure, (decimal)exp);
                    m_cfg.ExposureUs = exp;
                }
                if (gain >= 0)
                {
                    m_numGain.Value = ClampNum(m_numGain, (decimal)gain);
                    m_cfg.Gain = gain;
                }
                Log(string.Format("已读取左相机当前参数: 曝光={0:0}us, 增益={1:0.0}dB(点\"应用曝光/增益\"才会修改)", m_numExposure.Value, m_numGain.Value));
            }
            ArrangePreview();
            OnContinuousChanged(null, null);
        }

        private void OnClose(object sender, EventArgs e)
        {
            m_cam.CloseAll();
            ArrangePreview();
            SetStatus("相机已关闭");
            Log("相机已关闭");
        }

        private void OnApplyParam(object sender, EventArgs e)
        {
            float exp = (float)m_numExposure.Value;
            float gain = (float)m_numGain.Value;
            int r1 = m_cam.Left.Opened ? m_cam.SetExposure(m_cam.Left, exp) : -1;
            int r2 = m_cam.Right.Opened ? m_cam.SetExposure(m_cam.Right, exp) : -1;
            int r3 = m_cam.Left.Opened ? m_cam.SetGain(m_cam.Left, gain) : -1;
            int r4 = m_cam.Right.Opened ? m_cam.SetGain(m_cam.Right, gain) : -1;
            int fail = 0;
            if (m_cam.Left.Opened && r1 != 0) fail = r1;
            else if (m_cam.Right.Opened && r2 != 0) fail = r2;
            else if (m_cam.Left.Opened && r3 != 0) fail = r3;
            else if (m_cam.Right.Opened && r4 != 0) fail = r4;
            Log(string.Format("应用参数 曝光={0}us 增益={1}dB → {2}", exp, gain,
                fail == 0 ? "OK" : string.Format("部分失败(首个错误 0x{0:x8})", fail)));
        }

        // ch: 自动曝光开关
        private void OnAutoExpChanged(object sender, EventArgs e)
        {
            if (m_chkAutoExp == null || m_cam == null)
            {
                return;
            }
            if (!m_cam.Left.Opened && !m_cam.Right.Opened)
            {
                return;
            }
            bool on = m_chkAutoExp.Checked;
            int r1 = m_cam.Left.Opened ? m_cam.SetAutoExposure(m_cam.Left, on) : -1;
            int r2 = m_cam.Right.Opened ? m_cam.SetAutoExposure(m_cam.Right, on) : -1;
            Log(string.Format("自动曝光 → {0}(左=0x{1:x8}, 右=0x{2:x8})",
                on ? "开启(连续)" : "关闭(固定曝光)", r1, r2));
        }

        // ch: 测试图:验证 Mat→画面 显示链路
        private void OnShowTestPattern(object sender, EventArgs e)
        {
            Mat test = new Mat(480, 640, MatType.CV_8UC3, new Scalar(60, 60, 60));
            Cv2.Circle(test, 320, 240, 140, new Scalar(0, 0, 255), 3);
            Cv2.Circle(test, 320, 240, 60, new Scalar(0, 255, 0), -1);
            Cv2.Line(test, 0, 0, 640, 480, new Scalar(255, 255, 0), 3);
            Cv2.Line(test, 640, 0, 0, 480, new Scalar(0, 255, 255), 3);
            Cv2.PutText(test, "TEST", new Point(20, 60), HersheyFonts.HersheySimplex, 2, new Scalar(255, 255, 255), 3);
            ShowMat(m_picLeft, test);
            test.Dispose();
            Log("测试图已显示在左画面: 看到彩色图形 → 显示链路正常,黑屏问题在相机侧;看不到 → 显示链路有问题,把日志发我");
        }

        // ch: 切换连续采集/软触发模式
        private void OnContinuousChanged(object sender, EventArgs e)
        {
            if (m_chkContinuous == null || m_cam == null)
            {
                return;
            }
            bool cont = m_chkContinuous.Checked;
            bool okL = m_cam.SetTriggerMode(m_cam.Left, cont);
            bool okR = m_cam.SetTriggerMode(m_cam.Right, cont);
            if (m_cam.Left.Opened || m_cam.Right.Opened)
            {
                Log(string.Format("采集模式 → {0}(左={1}, 右={2})",
                    cont ? "连续(调试)" : "软触发",
                    okL ? "OK" : "失败", okR ? "OK" : "失败"));
                SetStatus(string.Format("左右相机已打开 ({0})", cont ? "连续模式" : "软触发模式"));
            }
        }

        #endregion

        #region 实时预览

        private void OnUiTimer(object sender, EventArgs e)
        {
            // 软触发模式:定时触发取图(预览 10Hz);连续模式帧由相机自由上送
            if (m_cam.Left.Opened && m_cam.Left.TriggerEnabled)
            {
                m_cam.TriggerSoftware(m_cam.Left);
            }
            if (m_cam.Right.Opened && m_cam.Right.TriggerEnabled)
            {
                m_cam.TriggerSoftware(m_cam.Right);
            }
            UpdatePreview();
        }

        private void UpdatePreview()
        {
            Mat matL = m_cam.Left.Opened && (!IsHandEyePage || m_cmbHandEyeCam.SelectedIndex == 0) ? m_cam.Left.GetMat() : null;
            Mat matR = m_cam.Right.Opened && (!IsHandEyePage || m_cmbHandEyeCam.SelectedIndex == 1) ? m_cam.Right.GetMat() : null;

            // 灰度均值(判断画面是否本身全黑)
            double meanL = -1, meanR = -1;
            if (matL != null)
            {
                Scalar sL = Cv2.Mean(matL);
                meanL = sL.Val0;
            }
            if (matR != null)
            {
                Scalar sR = Cv2.Mean(matR);
                meanR = sR.Val0;
            }
            if (m_cam.Left.Opened && meanL >= 0 && meanL < 5 && !m_warnedDarkL)
            {
                Log(string.Format("警告: 左画面接近全黑(灰度均值={0:0.0})。程序侧正常(帧已收到且显示链路正常),请检查: ①镜头盖 ②镜头光圈(拧到最亮) ③曝光加大(20000~50000us)+增益10~20dB ④用手电筒照镜头看画面是否有反应", meanL));
                m_warnedDarkL = true;
            }
            if (m_cam.Right.Opened && meanR >= 0 && meanR < 5 && !m_warnedDarkR)
            {
                Log(string.Format("警告: 右画面接近全黑(灰度均值={0:0.0})。程序侧正常,请检查镜头盖/光圈/曝光", meanR));
                m_warnedDarkR = true;
            }

            // 有帧但转换失败 → 告警(定位黑屏的关键诊断)
            if (!IsHandEyePage && matL == null && m_cam.Left.Opened && m_cam.Left.LastFrameNum > 0 && !m_warnedConvL)
            {
                Log(string.Format("警告: 左相机收到 {0} 帧但转换图像失败 —— 像素格式={1}, 尺寸={2}x{3}。请检查相机像素格式",
                    m_cam.Left.LastFrameNum, m_cam.Left.LastPixelType, m_cam.Left.LastWidth, m_cam.Left.LastHeight));
                m_warnedConvL = true;
            }
            if (!IsHandEyePage && matR == null && m_cam.Right.Opened && m_cam.Right.LastFrameNum > 0 && !m_warnedConvR)
            {
                Log(string.Format("警告: 右相机收到 {0} 帧但转换图像失败 —— 像素格式={1}, 尺寸={2}x{3}。请检查相机像素格式",
                    m_cam.Right.LastFrameNum, m_cam.Right.LastPixelType, m_cam.Right.LastWidth, m_cam.Right.LastHeight));
                m_warnedConvR = true;
            }

            using (matL)
            using (matR)
            {
                bool rectify = ShowRectifiedPreview;
                using (Mat left = rectify && matL != null ? StereoCalibrator.Rectify(matL, true, m_calib) : null)
                using (Mat right = rectify && matR != null ? StereoCalibrator.Rectify(matR, false, m_calib) : null)
                {
                    ShowMat(m_picLeft, left ?? matL);
                    ShowMat(m_picRight, right ?? matR);
                }
            }

            if (m_cam.Left.Opened || m_cam.Right.Opened)
            {
                string lf = m_cam.Left.Opened
                    ? string.Format("{0}{1} ({2} {3}x{4}{5})", m_cam.Left.LastFrameNum,
                        m_cam.Left.LastFrameNum == 0 ? "(无帧!)" : "",
                        m_cam.Left.LastPixelType, m_cam.Left.LastWidth, m_cam.Left.LastHeight,
                        meanL >= 0 ? string.Format(", 均值:{0:0.0}", meanL) : "")
                    : "-";
                string rf = m_cam.Right.Opened
                    ? string.Format("{0}{1} ({2} {3}x{4}{5})", m_cam.Right.LastFrameNum,
                        m_cam.Right.LastFrameNum == 0 ? "(无帧!)" : "",
                        m_cam.Right.LastPixelType, m_cam.Right.LastWidth, m_cam.Right.LastHeight,
                        meanR >= 0 ? string.Format(", 均值:{0:0.0}", meanR) : "")
                    : "-";
                SetStatus(string.Format("左帧号: {0}  右帧号: {1}  标定: {2}",
                    lf, rf,
                    (m_calib != null && m_calib.IsReady) ? "已加载" : "未加载"));

                // 打开 5 秒后仍无帧 → 日志告警
                if (!m_warnedNoFrame && (DateTime.Now - m_openTime).TotalSeconds > 5)
                {
                    bool noLeft = m_cam.Left.Opened && m_cam.Left.LastFrameNum == 0;
                    bool noRight = m_cam.Right.Opened && m_cam.Right.LastFrameNum == 0;
                    if (noLeft || noRight)
                    {
                        Log("警告: 打开相机 5 秒后仍未收到图像帧 —— 先排查: ①镜头盖/光圈 ②相机网线/供电 ③触发模式(可勾选\"连续采集模式\"试试)");
                        m_warnedNoFrame = true;
                    }
                }
            }
        }

        #endregion

        #region 标定

        private async void CaptureCalibImage(bool left, bool right)
        {
            if (!left && !right) return;
            if ((left && !m_cam.Left.Opened) || (right && !m_cam.Right.Opened))
            {
                Log("请先打开要采集的相机");
                return;
            }
            BeginWork("正在采集标定图…");
            try
            {
                string dir = CalibImageDir;
                bool pair = left && right;
                int id = (pair ? m_calibPairCount : left ? m_calibLCount : m_calibRCount) + 1;
                string prefix = pair ? "calibPair" : "calib";
                string pathL = Path.Combine(dir, prefix + "L_" + id.ToString("D4") + ".bmp");
                string pathR = Path.Combine(dir, prefix + "R_" + id.ToString("D4") + ".bmp");
                if ((left && File.Exists(pathL)) || (right && File.Exists(pathR)))
                    throw new IOException("目标文件已存在，请检查标定图编号");
                uint fl = m_cam.Left.LastFrameNum, fr = m_cam.Right.LastFrameNum;
                if (left && m_cam.Left.TriggerEnabled && m_cam.TriggerSoftware(m_cam.Left) != 0)
                    throw new IOException("左相机触发失败");
                if (right && m_cam.Right.TriggerEnabled && m_cam.TriggerSoftware(m_cam.Right) != 0)
                    throw new IOException("右相机触发失败");
                await Task.Run(delegate {
                    if ((left && !m_cam.Left.WaitNewFrame(fl,2000)) || (right && !m_cam.Right.WaitNewFrame(fr,2000)))
                        throw new IOException("等待新帧超时，未保存");
                    if (left && m_cam.SaveLatestBmp(m_cam.Left,pathL) != 0) throw new IOException("左图写入失败");
                    if (right && m_cam.SaveLatestBmp(m_cam.Right,pathR) != 0)
                        throw new IOException(pair ? "右图写入失败，请核对左图 " + pathL : "右图写入失败");
                });
                Log((pair ? "双目对" : left ? "左图" : "右图") + "已保存   #" + id);
            }
            catch (Exception ex) { Log("采集失败  " + ex.Message); }
            finally { EndWork(); RestoreImageCounts(); }
        }

        private void UpdateCalibCount()
        {
            m_lblCalibCount.Text = string.Format("左 {0}    右 {1}    双目 {2}", m_calibLCount, m_calibRCount, m_calibPairCount);
        }

        private void OnClearCalib(object sender, EventArgs e)
        {
            if (MessageBox.Show(this, "将删除目录中全部单目和双目标定图。确定清空？","清空标定图",
                MessageBoxButtons.OKCancel, MessageBoxIcon.Warning, MessageBoxDefaultButton.Button2) != DialogResult.OK) return;
            string dir = CalibImageDir;
            foreach (string f in Directory.GetFiles(dir, "calibL_*.bmp")) File.Delete(f);
            foreach (string f in Directory.GetFiles(dir, "calibR_*.bmp")) File.Delete(f);
            foreach (string f in Directory.GetFiles(dir, "calibPair*.bmp")) File.Delete(f);
            m_calibLCount = m_calibRCount = m_calibPairCount = 0;
            UpdateCalibCount();
            Log("标定图已清空");
        }

        // ch: 加载标定图;names 与返回列表一一对应(文件名),读不出来的文件两边都不加
        private static List<Mat> LoadCalibImages(string dir, string prefix, List<string> names)
        {
            List<Mat> images = new List<Mat>();
            if (names != null) names.Clear();
            string[] files = Directory.GetFiles(dir, prefix + "_*.bmp");
            Array.Sort(files);
            foreach (string f in files)
            {
                Mat img = Cv2.ImRead(f, ImreadModes.Grayscale);
                if (!img.Empty())
                {
                    images.Add(img);
                    if (names != null) names.Add(Path.GetFileName(f));
                }
                else
                {
                    img.Dispose();
                }
            }
            return images;
        }

        // ch: 日志列出未找到角点的文件(最多 10 个),方便去文件夹里删掉或重拍
        private void LogBadFiles(List<string> badNames)
        {
            int n = Math.Min(badNames.Count, 10);
            for (int i = 0; i < n; i++)
            {
                Log("  未找到角点: " + badNames[i]);
            }
            if (badNames.Count > n)
            {
                Log(string.Format("  ... 共 {0} 个未找到角点(其余略)", badNames.Count));
            }
        }

        private void EnsureCalibData()
        {
            if (m_calib == null)
            {
                m_calib = new StereoCalibData();
            }
        }

        private async void CalibMono(bool isLeft)
        {
            BeginWork("正在提取角点并标定相机…");
            try
            {
                string dir = CalibImageDir;
                int cols = (int)m_numBoardCols.Value;
                int rows = (int)m_numBoardRows.Value;
                float square = (float)m_numBoardSquare.Value;
                List<string> names = new List<string>();
                List<Mat> images = await Task.Run(() => LoadCalibImages(dir, isLeft ? "calibL" : "calibR", names));
                if (images.Count < 8)
                {
                    Log(string.Format("标定图不足({0} 张),至少 8 张(建议 12 张以上)", images.Count));
                    ReleaseImages(images);
                    return;
                }
                EnsureCalibData();
                Mat K = new Mat(3, 3, MatType.CV_64FC1, new Scalar(0));
                Mat D = new Mat(1, 5, MatType.CV_64FC1, new Scalar(0));
                Size imageSize = new Size(images[0].Cols, images[0].Rows);
                List<int> badIdx = new List<int>();
                double rms;
                try { rms = await Task.Run(() => StereoCalibrator.CalibrateMono(images, imageSize, cols, rows, square, K, D, badIdx, 8)); }
                finally { ReleaseImages(images); }
                if (badIdx.Count > 0)
                {
                    LogBadFiles(BuildBadNames(badIdx, names));
                }
                if (rms < 0)
                {
                    K.Dispose();
                    D.Dispose();
                    Log(string.Format("{0}相机标定失败: 有效图不足 8 张(共 {1} 张)", isLeft ? "左" : "右", names.Count));
                    return;
                }
                if (isLeft)
                {
                    if (m_calib.K1 != null) m_calib.K1.Dispose();
                    if (m_calib.D1 != null) m_calib.D1.Dispose();
                    m_calib.K1 = K;
                    m_calib.D1 = D;
                }
                else
                {
                    if (m_calib.K2 != null) m_calib.K2.Dispose();
                    if (m_calib.D2 != null) m_calib.D2.Dispose();
                    m_calib.K2 = K;
                    m_calib.D2 = D;
                }
                m_calib.ImageSize = imageSize;
                m_calib.Loaded = false;
                Log(string.Format("{0}相机单目标定完成: 有效 {1}/{2} 张图, RMS={3:0.000} px",
                    isLeft ? "左" : "右", names.Count - badIdx.Count, names.Count, rms));
                UpdateCalibStatus();
            }
            catch (Exception ex) { Log("标定失败  " + ex.Message); }
            finally { EndWork(); }
        }

        // ch: 坏图下标 → 文件名字符串列表
        private static List<string> BuildBadNames(List<int> badIdx, List<string> names)
        {
            List<string> bad = new List<string>();
            foreach (int i in badIdx)
            {
                bad.Add(i >= 0 && i < names.Count ? names[i] : ("#" + i));
            }
            return bad;
        }

        private async void CalibStereo()
        {
            BeginWork("正在提取角点并标定相机…");
            try
            {
                string dir = CalibImageDir;
                int cols = (int)m_numBoardCols.Value;
                int rows = (int)m_numBoardRows.Value;
                float square = (float)m_numBoardSquare.Value;
                List<string> namesL = new List<string>();
                List<string> namesR = new List<string>();
                List<Mat> imgL = await Task.Run(() => LoadCalibImages(dir, "calibPairL", namesL));
                List<Mat> imgR = await Task.Run(() => LoadCalibImages(dir, "calibPairR", namesR));
                if (imgL.Count < 8 || imgR.Count != imgL.Count)
                {
                    Log(string.Format("双目标定对不足(左 {0} / 右 {1}),至少 8 对(建议 12 对以上)", imgL.Count, imgR.Count));
                    ReleaseImages(imgL);
                    ReleaseImages(imgR);
                    return;
                }
                for (int i = 0; i < namesL.Count; i++)
                {
                    if (namesL[i].Replace("calibPairL","calibPairR") != namesR[i])
                    {
                        ReleaseImages(imgL); ReleaseImages(imgR);
                        Log("左右图编号不匹配，请检查 " + namesL[i] + " 与 " + namesR[i]);
                        return;
                    }
                }
                EnsureCalibData();
                Mat K1 = new Mat(3, 3, MatType.CV_64FC1, new Scalar(0));
                Mat D1 = new Mat(1, 5, MatType.CV_64FC1, new Scalar(0));
                Mat K2 = new Mat(3, 3, MatType.CV_64FC1, new Scalar(0));
                Mat D2 = new Mat(1, 5, MatType.CV_64FC1, new Scalar(0));
                Mat R = new Mat(3, 3, MatType.CV_64FC1, new Scalar(0));
                Mat T = new Mat(3, 1, MatType.CV_64FC1, new Scalar(0));
                Size imageSize = new Size(imgL[0].Cols, imgL[0].Rows);
                List<int> badIdx = new List<int>();
                double rms;
                try { rms = await Task.Run(() => StereoCalibrator.CalibrateStereo(imgL, imgR, imageSize, cols, rows, square, K1, D1, K2, D2, R, T, badIdx, 8)); }
                finally { ReleaseImages(imgL); ReleaseImages(imgR); }
                if (badIdx.Count > 0)
                {
                    List<string> bad = new List<string>();
                    foreach (int i in badIdx)
                    {
                        string l = (i >= 0 && i < namesL.Count) ? namesL[i] : "?";
                        string r = (i >= 0 && i < namesR.Count) ? namesR[i] : "?";
                        bad.Add(l + " / " + r);
                    }
                    LogBadFiles(bad);
                }
                if (rms < 0)
                {
                    K1.Dispose(); D1.Dispose(); K2.Dispose(); D2.Dispose(); R.Dispose(); T.Dispose();
                    Log(string.Format("双目标定失败: 有效对不足 8 对(共 {0} 对)", namesL.Count));
                    return;
                }

                // 更新标定数据并生成校正映射 + Q 矩阵
                if (m_calib.K1 != null) m_calib.K1.Dispose();
                if (m_calib.D1 != null) m_calib.D1.Dispose();
                if (m_calib.K2 != null) m_calib.K2.Dispose();
                if (m_calib.D2 != null) m_calib.D2.Dispose();
                if (m_calib.R != null) m_calib.R.Dispose();
                if (m_calib.T != null) m_calib.T.Dispose();
                if (m_calib.Q != null) m_calib.Q.Dispose();
                m_calib.K1 = K1; m_calib.D1 = D1; m_calib.K2 = K2; m_calib.D2 = D2; m_calib.R = R; m_calib.T = T;
                m_calib.ImageSize = imageSize;
                m_calib.Loaded = false; // 等生成映射后再置 true

                bool ok = await Task.Run(() => StereoCalibrator.BuildRectifyMaps(m_calib));
                m_calib.Loaded = ok;
                if (ok)
                {
                    Log(string.Format("双目标定完成: 有效 {0}/{1} 对图, RMS={2:0.000} px,基线≈{3:0.0} mm",
                        namesL.Count - badIdx.Count, namesL.Count, rms, Cv2.Norm(m_calib.T)));
                    UpdateCalibStatus();
                }
                else
                {
                    Log("立体校正映射生成失败");
                }
            }
            catch (Exception ex) { Log("标定失败  " + ex.Message); }
            finally { EndWork(); }
        }

        private void SaveCalib()
        {
            if (m_calib == null || !m_calib.Loaded || !m_calib.IsReady)
            {
                Log("没有可保存的标定结果(需先完成双目标定)");
                return;
            }
            StereoCalibrator.Save(m_calib, CalibPath);
            Log("标定已保存: " + CalibPath);
        }

        private void LoadCalib()
        {
            var next = StereoCalibrator.Load(CalibPath);
            if (next == null) { Log("双目标定文件加载失败，保留现有标定"); return; }
            if (m_calib != null) m_calib.Dispose();
            m_calib = next;
            Log("标定已加载 " + CalibPath);
            UpdateCalibStatus();
        }

        private void SaveMonoCalib()
        {
            EnsureCalibData();
            bool any = (m_calib.K1 != null && !m_calib.K1.Empty()) || (m_calib.K2 != null && !m_calib.K2.Empty());
            if (!any)
            {
                Log("没有可保存的单目内参(需先在标定页做单目标定)");
                return;
            }
            StereoCalibrator.SaveMono(m_calib, MonoCalibPath);
            Log("单目内参已保存: " + MonoCalibPath);
        }

        private void LoadMonoCalib()
        {
            StereoCalibData mono = StereoCalibrator.LoadMono(MonoCalibPath);
            if (mono == null)
            {
                Log("单目内参加载失败: " + MonoCalibPath);
                return;
            }
            EnsureCalibData();
            StereoCalibrator.MergeMono(m_calib, mono);
            m_intrinsic.SelectedIndex = 0;
            m_calib.Loaded = false;
            mono.Dispose();
            Log("单目内参已加载: " + MonoCalibPath);
            UpdateCalibStatus();
        }

        // ch: 导出当前双目预览或首对双目标定图的校正结果, 并检查垂直视差。
        private async void OnExportRectified(object sender, EventArgs e)
        {
            if (m_calib == null || !m_calib.IsReady)
            {
                Log("请先完成双目标定, 再导出校正图");
                return;
            }
            BeginWork("正在导出校正图…");
            Mat left = null, right = null, rectL = null, rectR = null;
            try
            {
                if (m_cam.Left.Opened && m_cam.Right.Opened)
                {
                    left = m_cam.Left.GetMat();
                    right = m_cam.Right.GetMat();
                }
                if (left == null || right == null)
                {
                    if (left != null) { left.Dispose(); left = null; }
                    if (right != null) { right.Dispose(); right = null; }
                    LoadFirstCalibPair(out left, out right);
                }
                if (left == null || right == null)
                {
                    throw new IOException("没有可用的双目图像: 请打开左右相机, 或在 CalibImages 中准备 calibPairL/R_*.bmp");
                }
                if (left.Width != m_calib.ImageSize.Width || left.Height != m_calib.ImageSize.Height ||
                    right.Width != m_calib.ImageSize.Width || right.Height != m_calib.ImageSize.Height)
                {
                    throw new InvalidDataException(string.Format(
                        "图像尺寸与标定不一致: 当前 {0}x{1}, 标定 {2}x{3}",
                        left.Width, left.Height, m_calib.ImageSize.Width, m_calib.ImageSize.Height));
                }
                await Task.Run(delegate
                {
                    rectL = StereoCalibrator.Rectify(left, true, m_calib);
                    rectR = StereoCalibrator.Rectify(right, false, m_calib);
                });
                if (rectL == null || rectR == null) throw new IOException("校正失败, 请检查标定数据");

                string stamp = DateTime.Now.ToString("yyyyMMdd_HHmmss_fff");
                string pathL = Path.Combine(RectifiedImageDir, "rectL_" + stamp + ".bmp");
                string pathR = Path.Combine(RectifiedImageDir, "rectR_" + stamp + ".bmp");
                if (!Cv2.ImWrite(pathL, rectL)) throw new IOException("左校正图写入失败");
                if (!Cv2.ImWrite(pathR, rectR)) throw new IOException("右校正图写入失败");

                string check = CheckRectifiedPair(rectL, rectR);
                Log("校正图已导出: " + pathL + "  /  " + pathR);
                Log(check);
            }
            catch (Exception ex) { Log("导出校正图失败  " + ex.Message); }
            finally
            {
                if (rectL != null) rectL.Dispose();
                if (rectR != null) rectR.Dispose();
                if (left != null) left.Dispose();
                if (right != null) right.Dispose();
                EndWork();
            }
        }

        private void LoadFirstCalibPair(out Mat left, out Mat right)
        {
            left = null; right = null;
            string[] files = Directory.GetFiles(CalibImageDir, "calibPairL_*.bmp");
            Array.Sort(files);
            foreach (string f in files)
            {
                string r = Path.Combine(Path.GetDirectoryName(f),
                    Path.GetFileName(f).Replace("calibPairL_", "calibPairR_"));
                if (!File.Exists(r)) continue;
                Mat l = Cv2.ImRead(f, ImreadModes.Grayscale);
                Mat rr = Cv2.ImRead(r, ImreadModes.Grayscale);
                if (l.Empty() || rr.Empty())
                {
                    l.Dispose(); rr.Dispose();
                    continue;
                }
                left = l; right = rr;
                return;
            }
        }

        // ch: 用棋盘角点检查校正后的垂直视差(应接近 0)和水平视差。
        private string CheckRectifiedPair(Mat rectL, Mat rectR)
        {
            int cols = (int)m_numBoardCols.Value;
            int rows = (int)m_numBoardRows.Value;
            Mat grayL = FrameConverter.ToGray(rectL);
            Mat grayR = FrameConverter.ToGray(rectR);
            try
            {
                Point2f[] cL, cR;
                if (!StereoCalibrator.FindBoard(grayL, cols, rows, out cL) ||
                    !StereoCalibrator.FindBoard(grayR, cols, rows, out cR))
                {
                    return "校正检查: 当前图未找到完整棋盘格, 已跳过垂直视差检查";
                }
                double sumV = 0, sumV2 = 0, sumU = 0;
                int n = Math.Min(cL.Length, cR.Length);
                for (int i = 0; i < n; i++)
                {
                    double dv = cL[i].Y - cR[i].Y;
                    double du = cL[i].X - cR[i].X;
                    sumV += dv; sumV2 += dv * dv; sumU += du;
                }
                double meanV = sumV / n;
                double rmsV = Math.Sqrt(sumV2 / n);
                double meanU = sumU / n;
                return string.Format(
                    "校正检查: 垂直视差 RMS={0:F3} px, 平均={1:F3} px; 水平视差平均={2:F3} px",
                    rmsV, meanV, meanU);
            }
            finally
            {
                if (grayL != rectL) grayL.Dispose();
                if (grayR != rectR) grayR.Dispose();
            }
        }

        private async void OnExportVisionNpz(object sender, EventArgs e)
        {
            using (SaveFileDialog dialog = new SaveFileDialog())
            {
                dialog.Filter = "NumPy NPZ (*.npz)|*.npz";
                dialog.FileName = "stereo.npz";
                dialog.Title = "导出视觉双目标定 NPZ";
                if (dialog.ShowDialog(this) != DialogResult.OK) return;

                string path = dialog.FileName;
                int cols = (int)m_numBoardCols.Value;
                int rows = (int)m_numBoardRows.Value;
                float square = (float)m_numBoardSquare.Value;
                BeginWork("正在按视觉约定重新标定…");
                List<Mat> left = new List<Mat>();
                List<Mat> right = new List<Mat>();
                try
                {
                    await Task.Run(delegate
                    {
                        string[] files = Directory.GetFiles(CalibImageDir, "calibPairL_*.bmp");
                        if (files.Length == 0)
                            files = Directory.GetFiles(CalibImageDir, "calibL_*.bmp");
                        Array.Sort(files);
                        foreach (string f in files)
                        {
                            string name = Path.GetFileName(f);
                            string otherName = name.Replace("calibPairL_", "calibPairR_")
                                .Replace("calibL_", "calibR_");
                            string other = Path.Combine(Path.GetDirectoryName(f), otherName);
                            if (!File.Exists(other)) continue;
                            Mat l = Cv2.ImRead(f, ImreadModes.Grayscale);
                            Mat r = Cv2.ImRead(other, ImreadModes.Grayscale);
                            if (l.Empty() || r.Empty())
                            {
                                l.Dispose(); r.Dispose();
                                continue;
                            }
                            left.Add(l);
                            right.Add(r);
                        }
                        string info;
                        StereoCalibrator.CalibrateVisionNpz(left, right, cols, rows, square, path, out info);
                        Log(info);
                    });
                }
                catch (Exception ex)
                {
                    Log("导出视觉 NPZ 失败  " + ex.Message);
                }
                finally
                {
                    foreach (Mat m in left) m.Dispose();
                    foreach (Mat m in right) m.Dispose();
                    EndWork();
                }
            }
        }

        private void OnTriangulate(object sender, EventArgs e)
        {
            if (m_calib == null || m_calib.R == null || m_calib.T == null ||
                m_calib.K1 == null || m_calib.K2 == null)
            {
                m_lblTri.Text = "请先完成双目标定";
                Log("三角化失败: 缺少双目标定参数");
                return;
            }
            Point2d l = new Point2d((double)m_numTriLx.Value, (double)m_numTriLy.Value);
            Point2d r = new Point2d((double)m_numTriRx.Value, (double)m_numTriRy.Value);
            Point3d p;
            if (!StereoCalibrator.TriangulatePoint(l, r, m_calib, out p))
            {
                m_lblTri.Text = "三角化失败, 请检查左右像素和标定参数";
                Log("三角化失败: 请检查左右像素和标定参数");
                return;
            }
            string text = string.Format("左相机坐标: X={0:F6}  Y={1:F6}  Z={2:F6} mm", p.X, p.Y, p.Z);
            m_lblTri.Text = text;
            Log(text);
        }

        private bool HasStereoParameters()
        {
            var data = m_calib;
            if (data == null) return false;
            foreach (var m in new[] {data.K1,data.D1,data.K2,data.D2,data.R,data.T})
                if (m == null || m.Empty()) return false;
            return true;
        }

        private void UpdateCalibStatus()
        {
            RefreshVerificationPage();
            ArrangePreview();
            if (m_calib != null && m_calib.IsReady)
            {
                m_lblCalibStatus.Text = "双目标定已就绪，可预览立体校正效果";
                m_lblCalibStatus.ForeColor = Color.DarkGreen;
            }
            else if (m_calib != null &&
                ((m_calib.K1 != null && !m_calib.K1.Empty()) || (m_calib.K2 != null && !m_calib.K2.Empty())))
            {
                m_lblCalibStatus.Text = "已加载单目内参，可用于手眼标定";
                m_lblCalibStatus.ForeColor = Color.DarkOrange;
            }
            else
            {
                m_lblCalibStatus.Text = "标定未就绪(需完成双目标定)";
                m_lblCalibStatus.ForeColor = Color.DarkRed;
            }
        }

        private static void ReleaseImages(List<Mat> images)
        {
            foreach (Mat m in images)
            {
                m.Dispose();
            }
            images.Clear();
        }

        #endregion

        #region 手眼标定

        private string HandEyePath
        {
            get { return Path.Combine(BaseDir, m_cfg.HandEyeFile); }
        }
        private string HandEyePosesPath
        {
            get { return Path.Combine(BaseDir, "handeye_poses.yml"); }
        }
        private string HandEyeImageDir
        {
            get
            {
                string dir = Path.Combine(BaseDir, "HandEyeImages");
                if (!Directory.Exists(dir))
                {
                    Directory.CreateDirectory(dir);
                }
                return dir;
            }
        }

        private CameraUnit GetHandEyeCam()
        {
            return m_cmbHandEyeCam.SelectedIndex == 1 ? m_cam.Right : m_cam.Left;
        }

        // ch: 按小数位选择同步末端位姿输入框的显示精度
        private void SetHeDecimals()
        {
            int dt = m_cmbHeDecTrans.SelectedIndex;
            int dr = m_cmbHeDecRot.SelectedIndex;
            m_numHeX.DecimalPlaces = dt;
            m_numHeY.DecimalPlaces = dt;
            m_numHeZ.DecimalPlaces = dt;
            m_numHeA.DecimalPlaces = dr;
            m_numHeB.DecimalPlaces = dr;
            m_numHeC.DecimalPlaces = dr;
        }

        // ch: 将角度折算到 [-180,180],只改变数值表示,不改变旋转本身。
        private static double NormalizeAngleDeg(double angle)
        {
            double result = angle % 360.0;
            if (result > 180.0) result -= 360.0;
            if (result < -180.0) result += 360.0;
            return result;
        }

        // ch: 后台读取钱江 C2 直角位姿,成功后回到 UI 线程填充六个输入框。
        //     只发送只读 @C2&,不自动拍照,也不向机械臂发送任何运动命令。
        private async void OnHeReadPose(object sender, EventArgs e)
        {
            string host = m_txtRobotHost.Text.Trim();
            int port = (int)m_numRobotPort.Value;
            int timeoutMs = Math.Max(200, m_cfg.RobotTimeoutMs);
            if (host.Length == 0)
            {
                Log("请先填写机械臂 IP");
                return;
            }

            bool useTool = m_chkRobotUseTool.Checked;
            double toolX = (double)m_numRobotToolX.Value;
            double toolY = (double)m_numRobotToolY.Value;
            double toolZ = (double)m_numRobotToolZ.Value;
            double toolA = (double)m_numRobotToolA.Value;
            double toolB = (double)m_numRobotToolB.Value;
            double toolC = (double)m_numRobotToolC.Value;

            BeginWork("正在读取末端位姿…");
            m_btnHeReadPose.Enabled = false;
            m_btnHeCapture.Enabled = false; // 防止读取途中用旧输入框数值采集
            SetStatus("正在读取示教器位姿...");
            try
            {
                Log(string.Format("正在读取钱江直角位姿: {0}:{1}, 指令 @C2&", host, port));
                QjCartesianPose e0Pose = await Task.Run(() =>
                    QjRobotClient.ReadCurrentCartesian(host, port, timeoutMs));
                if (IsDisposed || Disposing) return;

                QjCartesianPose pose = e0Pose;
                string frameName = "E0/法兰";
                if (useTool)
                {
                    pose = QjRobotClient.ComposeToolToBase(e0Pose,
                        toolX, toolY, toolZ, toolA, toolB, toolC);
                    frameName = "E1工具";
                    Log(string.Format(CultureInfo.InvariantCulture,
                        "C2原始E0位姿: XYZ=({0:0.000000},{1:0.000000},{2:0.000000})mm, ABC=({3:0.000000},{4:0.000000},{5:0.000000})deg",
                        e0Pose.X, e0Pose.Y, e0Pose.Z, e0Pose.A, e0Pose.B, e0Pose.C));
                }

                if (Math.Abs(pose.X) > 9999 || Math.Abs(pose.Y) > 9999 || Math.Abs(pose.Z) > 9999)
                    throw new InvalidDataException("末端超出输入范围，未填入");
                m_numHeX.Value = ClampNum(m_numHeX, (decimal)pose.X);
                m_numHeY.Value = ClampNum(m_numHeY, (decimal)pose.Y);
                m_numHeZ.Value = ClampNum(m_numHeZ, (decimal)pose.Z);
                m_numHeA.Value = ClampNum(m_numHeA, (decimal)NormalizeAngleDeg(pose.A));
                m_numHeB.Value = ClampNum(m_numHeB, (decimal)NormalizeAngleDeg(pose.B));
                m_numHeC.Value = ClampNum(m_numHeC, (decimal)NormalizeAngleDeg(pose.C));
                Log(string.Format(CultureInfo.InvariantCulture,
                    "{0}位姿读取成功: XYZ=({1:0.000000},{2:0.000000},{3:0.000000})mm, ABC=({4:0.000000},{5:0.000000},{6:0.000000})deg",
                    frameName, pose.X, pose.Y, pose.Z, pose.A, pose.B, pose.C));
                Notice(frameName + "位姿已填入，请核对示教器并保持静止");
            }
            catch (Exception ex)
            {
                if (!IsDisposed && !Disposing)
                {
                    Notice("读取失败，输入框保留旧值，请重新核对  " + ex.Message);
                }
            }
            finally
            {
                if (!IsDisposed && !Disposing)
                {
                    EndWork();
                    m_btnHeReadPose.Enabled = true;
                    m_btnHeCapture.Enabled = true;
                }
            }
        }

        // ch: 手眼验证/像素目标共用: 所选相机点 -> [末端 ->] 基座系点
        private static void TransformCameraPointToBase(HandEyeResult he, string caseType, double[] cameraPoint,
            double[] verifyPose, out double[] toolPoint, out double[] basePoint)
        {
            toolPoint = null;
            basePoint = new double[3];
            if (caseType == HandEyeCalibrator.CaseEyeInHand)
            {
                // P_base = B_verify · X · P_cam
                toolPoint = new double[3];
                HandEyeCalibrator.TransformPoint(he.R, he.T, cameraPoint, toolPoint);
                double[,] baseR = new double[3, 3];
                double[] baseT = { verifyPose[0], verifyPose[1], verifyPose[2] };
                HandEyeCalibrator.EulerToR(verifyPose[3], verifyPose[4], verifyPose[5], baseR);
                HandEyeCalibrator.TransformPoint(baseR, baseT, toolPoint, basePoint);
            }
            else
            {
                // P_base = X · P_cam
                HandEyeCalibrator.TransformPoint(he.R, he.T, cameraPoint, basePoint);
            }
        }

        private static bool IsFinitePoint(double[] p)
        {
            return p != null && p.Length == 3 &&
                !double.IsNaN(p[0]) && !double.IsInfinity(p[0]) &&
                !double.IsNaN(p[1]) && !double.IsInfinity(p[1]) &&
                !double.IsNaN(p[2]) && !double.IsInfinity(p[2]);
        }

        private double[] ReadVerifyPoseFields()
        {
            if (Scene == HandEyeCalibrator.CaseEyeToHand) return null;
            return new[]
            {
                (double)m_numVerifyPoseX.Value,
                (double)m_numVerifyPoseY.Value,
                (double)m_numVerifyPoseZ.Value,
                (double)m_numVerifyPoseA.Value,
                (double)m_numVerifyPoseB.Value,
                (double)m_numVerifyPoseC.Value
            };
        }

        // ch: 验证:输入相机系点 → 输出基座系点(按当前选中场景)
        private void OnHeVerify(object sender, EventArgs e)
        {
            string caseType = m_scene.SelectedIndex == 0
                ? HandEyeCalibrator.CaseEyeInHand
                : HandEyeCalibrator.CaseEyeToHand;
            HandEyeResult he;
            if (!m_handEye.TryGetValue(caseType, out he) || he == null || !he.Valid || (he.Camera >= 0 && he.Camera != m_cmbHandEyeCam.SelectedIndex))
            {
                m_lblHeVerify.Text = "请先求解手眼变换";
                return;
            }
            double[] p = { (double)m_numVfyX.Value, (double)m_numVfyY.Value, (double)m_numVfyZ.Value };
            double[] toolPoint, pb;
            TransformCameraPointToBase(he, caseType, p, ReadVerifyPoseFields(), out toolPoint, out pb);
            if (!IsFinitePoint(pb))
            {
                m_lblHeVerify.Text = "变换结果无效";
                return;
            }
            m_lblHeVerify.Text = string.Format("基座   ({0:F6}, {1:F6}, {2:F6}) mm", pb[0], pb[1], pb[2]);
        }

        // ch: 与手眼采集同一套 SDK 读取逻辑，直接读取当前末端位姿填入验证位姿
        private async void OnVerifyReadPose(object sender, EventArgs e)
        {
            string host = m_txtRobotHost.Text.Trim();
            int port = (int)m_numRobotPort.Value;
            int timeoutMs = Math.Max(200, m_cfg.RobotTimeoutMs);
            if (host.Length == 0)
            {
                Log("请先填写机械臂 IP");
                return;
            }

            bool useTool = m_chkRobotUseTool.Checked;
            double toolX = (double)m_numRobotToolX.Value;
            double toolY = (double)m_numRobotToolY.Value;
            double toolZ = (double)m_numRobotToolZ.Value;
            double toolA = (double)m_numRobotToolA.Value;
            double toolB = (double)m_numRobotToolB.Value;
            double toolC = (double)m_numRobotToolC.Value;

            BeginWork("正在读取当前末端位姿…");
            m_btnVerifyReadPose.Enabled = false;
            m_btnVerifyPixels.Enabled = false;
            SetStatus("正在读取示教器位姿...");
            try
            {
                Log(string.Format("正在读取钱江直角位姿: {0}:{1}, 指令 @C2&", host, port));
                QjCartesianPose e0Pose = await Task.Run(() =>
                    QjRobotClient.ReadCurrentCartesian(host, port, timeoutMs));
                if (IsDisposed || Disposing) return;

                QjCartesianPose pose = e0Pose;
                string frameName = "E0/法兰";
                if (useTool)
                {
                    pose = QjRobotClient.ComposeToolToBase(e0Pose,
                        toolX, toolY, toolZ, toolA, toolB, toolC);
                    frameName = "E1工具";
                    Log(string.Format(CultureInfo.InvariantCulture,
                        "C2原始E0位姿: XYZ=({0:0.000000},{1:0.000000},{2:0.000000})mm, ABC=({3:0.000000},{4:0.000000},{5:0.000000})deg",
                        e0Pose.X, e0Pose.Y, e0Pose.Z, e0Pose.A, e0Pose.B, e0Pose.C));
                }

                if (Math.Abs(pose.X) > 9999 || Math.Abs(pose.Y) > 9999 || Math.Abs(pose.Z) > 9999)
                    throw new InvalidDataException("末端超出输入范围，未填入");
                m_numVerifyPoseX.Value = ClampNum(m_numVerifyPoseX, (decimal)pose.X);
                m_numVerifyPoseY.Value = ClampNum(m_numVerifyPoseY, (decimal)pose.Y);
                m_numVerifyPoseZ.Value = ClampNum(m_numVerifyPoseZ, (decimal)pose.Z);
                m_numVerifyPoseA.Value = ClampNum(m_numVerifyPoseA, (decimal)NormalizeAngleDeg(pose.A));
                m_numVerifyPoseB.Value = ClampNum(m_numVerifyPoseB, (decimal)NormalizeAngleDeg(pose.B));
                m_numVerifyPoseC.Value = ClampNum(m_numVerifyPoseC, (decimal)NormalizeAngleDeg(pose.C));
                Log(string.Format(CultureInfo.InvariantCulture,
                    "{0}位姿读取成功: XYZ=({1:0.000000},{2:0.000000},{3:0.000000})mm, ABC=({4:0.000000},{5:0.000000},{6:0.000000})deg",
                    frameName, pose.X, pose.Y, pose.Z, pose.A, pose.B, pose.C));
                Notice(frameName + "验证位姿已读取，请核对示教器后进行变换验证");
            }
            catch (Exception ex)
            {
                if (!IsDisposed && !Disposing)
                {
                    Notice("读取失败，输入框保留旧值，请重新核对  " + ex.Message);
                }
            }
            finally
            {
                if (!IsDisposed && !Disposing)
                {
                    EndWork();
                    m_btnVerifyReadPose.Enabled = true;
                    m_btnVerifyPixels.Enabled = true;
                }
            }
        }

        // ch: 左右原始像素 -> 左相机三维点 -> 末端 -> 基座（使用验证页当前末端位姿）
        private void OnVerifyPixels(object sender, EventArgs e)
        {
            string caseType = m_scene.SelectedIndex == 0
                ? HandEyeCalibrator.CaseEyeInHand
                : HandEyeCalibrator.CaseEyeToHand;
            HandEyeResult he;
            if (!m_handEye.TryGetValue(caseType, out he) || he == null || !he.Valid)
            {
                m_lblHeVerify.Text = "请先求解手眼变换";
                Log("像素目标计算失败: 请先求解手眼变换");
                return;
            }
            if (m_cmbHandEyeCam.SelectedIndex != 0 || (he.Camera >= 0 && he.Camera != 0))
            {
                const string msg = "像素目标在左相机坐标系，请选择左相机手眼结果";
                m_lblHeVerify.Text = msg;
                Log("像素目标计算失败: 当前手眼结果不是左相机");
                return;
            }
            if (!HasStereoParameters())
            {
                const string msg = "请先完成或加载双目标定（calib.yml）";
                m_lblHeVerify.Text = msg;
                Log("像素目标计算失败: 缺少完整双目标定参数");
                return;
            }

            Point2d l = new Point2d((double)m_numVerifyPixelLx.Value, (double)m_numVerifyPixelLy.Value);
            Point2d r = new Point2d((double)m_numVerifyPixelRx.Value, (double)m_numVerifyPixelRy.Value);
            Point3d cameraPoint;
            if (!StereoCalibrator.TriangulatePoint(l, r, m_calib, out cameraPoint))
            {
                const string msg = "三角化失败，请检查左右像素和标定参数";
                m_lblHeVerify.Text = msg;
                Log("像素目标计算失败: " + msg);
                return;
            }
            double[] pCam = { cameraPoint.X, cameraPoint.Y, cameraPoint.Z };
            double[] verifyPose = ReadVerifyPoseFields();
            double[] pTool, pBase;
            try
            {
                TransformCameraPointToBase(he, caseType, pCam, verifyPose, out pTool, out pBase);
            }
            catch (Exception ex)
            {
                m_lblHeVerify.Text = "变换失败";
                Log("像素目标变换失败: " + ex.Message);
                return;
            }
            if (!IsFinitePoint(pCam) || !IsFinitePoint(pBase) || (pTool != null && !IsFinitePoint(pTool)))
            {
                const string msg = "计算结果无效";
                m_lblHeVerify.Text = msg;
                Log("像素目标计算失败: " + msg);
                return;
            }

            Log(string.Format(CultureInfo.InvariantCulture,
                "目标像素: 左=({0:F3},{1:F3}) 右=({2:F3},{3:F3}) px -> 左相机=({4:F6},{5:F6},{6:F6}) mm",
                l.X, l.Y, r.X, r.Y, pCam[0], pCam[1], pCam[2]));
            if (pTool != null)
            {
                Log(string.Format(CultureInfo.InvariantCulture,
                    "手眼变换: 末端=({0:F6},{1:F6},{2:F6}) mm；验证末端=({3:F6},{4:F6},{5:F6}) mm, ABC=({6:F6},{7:F6},{8:F6}) deg",
                    pTool[0], pTool[1], pTool[2],
                    verifyPose[0], verifyPose[1], verifyPose[2], verifyPose[3], verifyPose[4], verifyPose[5]));
            }
            Log(string.Format(CultureInfo.InvariantCulture,
                "目标基座坐标: ({0:F6}, {1:F6}, {2:F6}) mm", pBase[0], pBase[1], pBase[2]));
            m_lblHeVerify.Text = string.Format(CultureInfo.InvariantCulture,
                "基座   ({0:F6}, {1:F6}, {2:F6}) mm", pBase[0], pBase[1], pBase[2]);
        }

        #endregion

        #region 配置同步

        private void SyncConfigToControls()
        {
            m_numExposure.Value = ClampNum(m_numExposure, (decimal)m_cfg.ExposureUs);
            m_numGain.Value = ClampNum(m_numGain, (decimal)m_cfg.Gain);
            m_numBoardCols.Value = ClampNum(m_numBoardCols, m_cfg.BoardCols);
            m_numBoardRows.Value = ClampNum(m_numBoardRows, m_cfg.BoardRows);
            m_numBoardSquare.Value = ClampNum(m_numBoardSquare, (decimal)m_cfg.BoardSquareMm);
            m_txtRobotHost.Text = m_cfg.RobotHost;
            m_numRobotPort.Value = ClampNum(m_numRobotPort, m_cfg.RobotPort);
            m_chkRobotUseTool.Checked = m_cfg.RobotUseTool;
            m_numRobotToolX.Value = ClampNum(m_numRobotToolX, (decimal)m_cfg.RobotToolX);
            m_numRobotToolY.Value = ClampNum(m_numRobotToolY, (decimal)m_cfg.RobotToolY);
            m_numRobotToolZ.Value = ClampNum(m_numRobotToolZ, (decimal)m_cfg.RobotToolZ);
            m_numRobotToolA.Value = ClampNum(m_numRobotToolA, (decimal)m_cfg.RobotToolA);
            m_numRobotToolB.Value = ClampNum(m_numRobotToolB, (decimal)m_cfg.RobotToolB);
            m_numRobotToolC.Value = ClampNum(m_numRobotToolC, (decimal)m_cfg.RobotToolC);
            m_numVerifyPoseX.Value = ClampNum(m_numVerifyPoseX, (decimal)m_cfg.VerifyPoseX);
            m_numVerifyPoseY.Value = ClampNum(m_numVerifyPoseY, (decimal)m_cfg.VerifyPoseY);
            m_numVerifyPoseZ.Value = ClampNum(m_numVerifyPoseZ, (decimal)m_cfg.VerifyPoseZ);
            m_numVerifyPoseA.Value = ClampNum(m_numVerifyPoseA, (decimal)m_cfg.VerifyPoseA);
            m_numVerifyPoseB.Value = ClampNum(m_numVerifyPoseB, (decimal)m_cfg.VerifyPoseB);
            m_numVerifyPoseC.Value = ClampNum(m_numVerifyPoseC, (decimal)m_cfg.VerifyPoseC);
        }

        private static decimal ClampNum(NumericUpDown n, decimal v)
        {
            if (v < n.Minimum) return n.Minimum;
            if (v > n.Maximum) return n.Maximum;
            return v;
        }

        private void SyncControlsToConfig()
        {
            m_cfg.ExposureUs = (double)m_numExposure.Value;
            m_cfg.Gain = (double)m_numGain.Value;
            m_cfg.BoardCols = (int)m_numBoardCols.Value;
            m_cfg.BoardRows = (int)m_numBoardRows.Value;
            m_cfg.BoardSquareMm = (double)m_numBoardSquare.Value;
            m_cfg.RobotHost = m_txtRobotHost.Text.Trim();
            m_cfg.RobotPort = (int)m_numRobotPort.Value;
            m_cfg.RobotUseTool = m_chkRobotUseTool.Checked;
            m_cfg.RobotToolX = (double)m_numRobotToolX.Value;
            m_cfg.RobotToolY = (double)m_numRobotToolY.Value;
            m_cfg.RobotToolZ = (double)m_numRobotToolZ.Value;
            m_cfg.RobotToolA = (double)m_numRobotToolA.Value;
            m_cfg.RobotToolB = (double)m_numRobotToolB.Value;
            m_cfg.RobotToolC = (double)m_numRobotToolC.Value;
            m_cfg.VerifyPoseX = (double)m_numVerifyPoseX.Value;
            m_cfg.VerifyPoseY = (double)m_numVerifyPoseY.Value;
            m_cfg.VerifyPoseZ = (double)m_numVerifyPoseZ.Value;
            m_cfg.VerifyPoseA = (double)m_numVerifyPoseA.Value;
            m_cfg.VerifyPoseB = (double)m_numVerifyPoseB.Value;
            m_cfg.VerifyPoseC = (double)m_numVerifyPoseC.Value;
        }

        #endregion

        protected override void OnLoad(EventArgs e)
        {
            base.OnLoad(e);
            // 窗体完成布局后再定右侧面板宽度
            ArrangePreview();
            m_split.Panel1MinSize = 460;
            m_split.Panel2MinSize = 504;
            m_split.SplitterDistance = Math.Max(460, m_split.Width - 544);
        }

        protected override void OnFormClosing(FormClosingEventArgs e)
        {
            if (m_busy) { e.Cancel = true; SetStatus("正在处理，请稍后关闭"); return; }
            m_uiTimer.Stop();
            SyncControlsToConfig();
            m_cfg.Save(ConfigPath);
            m_cam.FinalizeSdk();
            if (m_calib != null)
            {
                m_calib.Dispose();
                m_calib = null;
            }
            base.OnFormClosing(e);
        }
    }
}
