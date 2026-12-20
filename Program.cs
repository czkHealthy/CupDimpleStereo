using System;
using System.Runtime.InteropServices;
using System.Windows.Forms;

namespace CupDimpleStereo
{
    static class Program
    {
        // ch: 附加父进程控制台(winexe 下输出自检报告用)
        [DllImport("kernel32.dll")]
        static extern bool AttachConsole(int dwProcessId);

        [STAThread]
        static void Main(string[] args)
        {
            // ch: 自检模式:合成数据验证手眼求解正确性后退出 | en: Self-test mode for hand-eye solver
            if (args != null && args.Length > 0 && args[0] == "--selftest")
            {
                AttachConsole(-1);
                string report;
                bool ok = HandEyeCalibrator.RunSelfTest(out report);
                Console.WriteLine(report);
                Environment.Exit(ok ? 0 : 1);
                return;
            }

            if (args.Length > 0 && args[0] == "--audit")
            {
                AttachConsole(-1);
                try
                {
                    if (args.Length != 5) throw new ArgumentException("--audit handeye_poses.yml mono.yml eye_in_hand 0");
                    Audit(args[1], args[2], args[3], int.Parse(args[4]));
                }
                catch (Exception ex) { Console.Error.WriteLine(ex.Message); Environment.ExitCode = 1; }
                return;
            }

            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new MainForm());
        }
        // 只读复算，不覆盖已有标定或位姿数据。
        private static void Audit(string file, string model, string scene, int camera)
        {
            var records = HandEyeCalibrator.LoadRecords(file);
            if (records == null) throw new ArgumentException("无法读取位姿文件");
            var poses = records.FindAll(p => p.BoardFound && p.CamIdx == camera && (p.Scene == "" || p.Scene == scene));
            var data = StereoCalibrator.LoadMono(model);
            if (data == null) throw new ArgumentException("无法读取相机内参");
            try
            {
                var k = camera == 0 ? data.K1 : data.K2;
                var d = camera == 0 ? data.D1 : data.D2;
                if (k == null || k.Empty()) throw new ArgumentException("缺少该相机的内参");
                Console.WriteLine("{0}   camera={1}   {2}/{3}   {4}",scene,camera,poses.Count,records.Count,model);
                foreach (var mode in new[] {HandEyeCalibrator.Objective.Pixels,HandEyeCalibrator.Objective.Space})
                {
                    var run = HandEyeCalibrator.Evaluate(scene,poses,k,d,HandEyeCalibrator.MethodAuto,mode,true,null);
                    var r = run.Result;
                    Console.WriteLine("{0}   chain={1:F6} mm   grid={2:F6} mm   holdout={3:F6} mm   px={4}",
                        mode,r.ResidualMm,r.GridRms,r.HoldoutRms,r.ReprojectionRmsPx < 0 ? "-" : r.ReprojectionRmsPx.ToString("F6"));
                    if (run.Holdout.Count != poses.Count) throw new InvalidOperationException("留一验证未完成 " + run.Report);
                    for (int i = 0; i < poses.Count; i++)
                        Console.WriteLine("#{0:00}   chain={1:F6} mm   holdout={2:F6} mm",
                            records.IndexOf(poses[i])+1, run.Residuals[i],run.Holdout[i]);
                }
            }
            finally { data.Dispose(); }
        }
    }
}
