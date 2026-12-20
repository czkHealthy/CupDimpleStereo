using System;
using System.Globalization;
using System.IO;
using System.Xml;

namespace CupDimpleStereo
{
    /// <summary>
    /// 相机绑定、标定板、参数文件及手眼标定设置。
    /// 存取为 XML 文件(config.xml)。
    /// </summary>
    public class AppConfig
    {
        // ---- 相机绑定(为空时按设备列表序号绑定) ----
        public string LeftSerial = "";
        public string RightSerial = "";

        // ---- 相机参数 ----
        public double ExposureUs = 5000.0;   // 曝光时间(微秒)
        public double Gain = 0.0;            // 增益(dB)

        // ---- 路径 ----
        public string CalibFile = "calib.yml";          // 标定结果文件
        public string MonoCalibFile = "mono.yml";       // 单目内参文件(仅内参,手眼标定可用)
        public string CalibImageDir = "CalibImages";    // 标定图保存目录

        // ---- 标定板(内角点) ----
        public int BoardCols = 11;
        public int BoardRows = 8;
        public double BoardSquareMm = 10.0f;

        // ---- 手眼标定 ----
        public string HandEyeFile = "handeye.yml";  // 手眼结果文件
        public string RobotHost = "192.168.2.100"; // 钱江控制器 TCP-SERVER 地址
        public int RobotPort = 9090;               // 外部通讯 TCP 端口
        public int RobotTimeoutMs = 1500;          // C2 位姿读取超时
        public bool RobotUseTool = true;           // true: C2(E0) 叠加工具偏移后作为 E1 位姿
        public double RobotToolX = 176.7138;       // E1 相对 E0 的工具偏移(mm/deg)
        public double RobotToolY = -6.3327;
        public double RobotToolZ = 223.6307;
        public double RobotToolA = -179.92;
        public double RobotToolB = 0.02;
        public double RobotToolC = -0.02;
        public double VerifyPoseX, VerifyPoseY, VerifyPoseZ; // 手眼验证所用末端平移 (mm)
        public double VerifyPoseA, VerifyPoseB, VerifyPoseC; // 动轴 XYZ 角度 (deg)

        private static string GetNodeText(XmlDocument doc, string name, string def)
        {
            XmlNode node = doc.SelectSingleNode("Config/" + name);
            return (node != null && !string.IsNullOrEmpty(node.InnerText)) ? node.InnerText : def;
        }

        // 兼容旧版配置中的手眼验证位姿。
        private static double ReadVerifyPose(XmlDocument doc, string axis)
        {
            string value = GetNodeText(doc, "VerifyPose" + axis, GetNodeText(doc, "Meas" + axis, "0"));
            return double.Parse(value, CultureInfo.InvariantCulture);
        }

        public static AppConfig Load(string path)
        {
            AppConfig cfg = new AppConfig();
            if (File.Exists(path))
            {
                try
                {
                    XmlDocument doc = new XmlDocument();
                    doc.Load(path);

                    cfg.LeftSerial = GetNodeText(doc, "LeftSerial", cfg.LeftSerial);
                    cfg.RightSerial = GetNodeText(doc, "RightSerial", cfg.RightSerial);
                    cfg.ExposureUs = double.Parse(GetNodeText(doc, "ExposureUs", cfg.ExposureUs.ToString(CultureInfo.InvariantCulture)), CultureInfo.InvariantCulture);
                    cfg.Gain = double.Parse(GetNodeText(doc, "Gain", cfg.Gain.ToString(CultureInfo.InvariantCulture)), CultureInfo.InvariantCulture);
                    cfg.CalibFile = GetNodeText(doc, "CalibFile", cfg.CalibFile);
                    cfg.MonoCalibFile = GetNodeText(doc, "MonoCalibFile", cfg.MonoCalibFile);
                    cfg.CalibImageDir = GetNodeText(doc, "CalibImageDir", cfg.CalibImageDir);
                    cfg.BoardCols = int.Parse(GetNodeText(doc, "BoardCols", cfg.BoardCols.ToString()));
                    cfg.BoardRows = int.Parse(GetNodeText(doc, "BoardRows", cfg.BoardRows.ToString()));
                    cfg.BoardSquareMm = double.Parse(GetNodeText(doc, "BoardSquareMm", cfg.BoardSquareMm.ToString(CultureInfo.InvariantCulture)), CultureInfo.InvariantCulture);
                    cfg.HandEyeFile = GetNodeText(doc, "HandEyeFile", cfg.HandEyeFile);
                    cfg.RobotHost = GetNodeText(doc, "RobotHost", cfg.RobotHost);
                    cfg.RobotPort = int.Parse(GetNodeText(doc, "RobotPort", cfg.RobotPort.ToString()));
                    cfg.RobotTimeoutMs = int.Parse(GetNodeText(doc, "RobotTimeoutMs", cfg.RobotTimeoutMs.ToString()));
                    cfg.RobotUseTool = GetNodeText(doc, "RobotUseTool", cfg.RobotUseTool ? "1" : "0") != "0";
                    cfg.RobotToolX = double.Parse(GetNodeText(doc, "RobotToolX", cfg.RobotToolX.ToString(CultureInfo.InvariantCulture)), CultureInfo.InvariantCulture);
                    cfg.RobotToolY = double.Parse(GetNodeText(doc, "RobotToolY", cfg.RobotToolY.ToString(CultureInfo.InvariantCulture)), CultureInfo.InvariantCulture);
                    cfg.RobotToolZ = double.Parse(GetNodeText(doc, "RobotToolZ", cfg.RobotToolZ.ToString(CultureInfo.InvariantCulture)), CultureInfo.InvariantCulture);
                    cfg.RobotToolA = double.Parse(GetNodeText(doc, "RobotToolA", cfg.RobotToolA.ToString(CultureInfo.InvariantCulture)), CultureInfo.InvariantCulture);
                    cfg.RobotToolB = double.Parse(GetNodeText(doc, "RobotToolB", cfg.RobotToolB.ToString(CultureInfo.InvariantCulture)), CultureInfo.InvariantCulture);
                    cfg.RobotToolC = double.Parse(GetNodeText(doc, "RobotToolC", cfg.RobotToolC.ToString(CultureInfo.InvariantCulture)), CultureInfo.InvariantCulture);
                    cfg.VerifyPoseX = ReadVerifyPose(doc, "X");
                    cfg.VerifyPoseY = ReadVerifyPose(doc, "Y");
                    cfg.VerifyPoseZ = ReadVerifyPose(doc, "Z");
                    cfg.VerifyPoseA = ReadVerifyPose(doc, "A");
                    cfg.VerifyPoseB = ReadVerifyPose(doc, "B");
                    cfg.VerifyPoseC = ReadVerifyPose(doc, "C");
                }
                catch (Exception)
                {
                    // 配置损坏时退回默认值
                }
            }
            return cfg;
        }

        public void Save(string path)
        {
            try
            {
                XmlDocument doc = new XmlDocument();
                XmlElement root = doc.CreateElement("Config");
                doc.AppendChild(root);

                Action<string, string> add = delegate(string name, string value)
                {
                    XmlElement e = doc.CreateElement(name);
                    e.InnerText = value;
                    root.AppendChild(e);
                };

                add("LeftSerial", LeftSerial);
                add("RightSerial", RightSerial);
                add("ExposureUs", ExposureUs.ToString(CultureInfo.InvariantCulture));
                add("Gain", Gain.ToString(CultureInfo.InvariantCulture));
                add("CalibFile", CalibFile);
                add("MonoCalibFile", MonoCalibFile);
                add("CalibImageDir", CalibImageDir);
                add("BoardCols", BoardCols.ToString());
                add("BoardRows", BoardRows.ToString());
                add("BoardSquareMm", BoardSquareMm.ToString(CultureInfo.InvariantCulture));
                add("HandEyeFile", HandEyeFile);
                add("RobotHost", RobotHost);
                add("RobotPort", RobotPort.ToString());
                add("RobotTimeoutMs", RobotTimeoutMs.ToString());
                add("RobotUseTool", RobotUseTool ? "1" : "0");
                add("RobotToolX", RobotToolX.ToString(CultureInfo.InvariantCulture));
                add("RobotToolY", RobotToolY.ToString(CultureInfo.InvariantCulture));
                add("RobotToolZ", RobotToolZ.ToString(CultureInfo.InvariantCulture));
                add("RobotToolA", RobotToolA.ToString(CultureInfo.InvariantCulture));
                add("RobotToolB", RobotToolB.ToString(CultureInfo.InvariantCulture));
                add("RobotToolC", RobotToolC.ToString(CultureInfo.InvariantCulture));
                add("VerifyPoseX", VerifyPoseX.ToString(CultureInfo.InvariantCulture));
                add("VerifyPoseY", VerifyPoseY.ToString(CultureInfo.InvariantCulture));
                add("VerifyPoseZ", VerifyPoseZ.ToString(CultureInfo.InvariantCulture));
                add("VerifyPoseA", VerifyPoseA.ToString(CultureInfo.InvariantCulture));
                add("VerifyPoseB", VerifyPoseB.ToString(CultureInfo.InvariantCulture));
                add("VerifyPoseC", VerifyPoseC.ToString(CultureInfo.InvariantCulture));

                doc.Save(path);
            }
            catch (Exception ex)
            {
                System.Diagnostics.Trace.WriteLine("Save config failed: " + ex.Message);
            }
        }
    }
}
