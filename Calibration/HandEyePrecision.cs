using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using OpenCvSharp;

namespace CupDimpleStereo
{
    public static partial class HandEyeCalibrator
    {
        public const double TargetMm = 0.0001;
        private static bool Finite(double x) { return !double.IsNaN(x) && !double.IsInfinity(x); }

        private static bool IsRigid(double[,] r, double[] t)
        {
            if (r == null || r.GetLength(0) != 3 || r.GetLength(1) != 3 || t == null || t.Length != 3)
                return false;
            foreach (double x in t) if (!Finite(x)) return false;
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                {
                    double dot = 0;
                    for (int k = 0; k < 3; k++) dot += r[i,k] * r[j,k];
                    if (!Finite(dot) || Math.Abs(dot - (i == j ? 1 : 0)) > 1e-5) return false;
                }
            return r[0,0]*(r[1,1]*r[2,2]-r[1,2]*r[2,1])
                 - r[0,1]*(r[1,0]*r[2,2]-r[1,2]*r[2,0])
                 + r[0,2]*(r[1,0]*r[2,1]-r[1,1]*r[2,0]) > 0;
        }

        public static string CheckPoses(string scene, List<HandEyePoseRecord> poses)
        {
            if (poses.Count < 4) return "至少需要 4 个有效位姿，建议 12 个以上";
            if (scene != CaseEyeInHand && scene != CaseEyeToHand) return "未知安装方式";
            var first = poses[0];
            string serial = "", frame = "";
            double[] major = new double[3];
            double span = 0, second = 0;
            var axes = new List<double[]>();
            foreach (var p in poses)
            {
                if (!p.BoardFound || !IsRigid(p.Rfb, p.Tfb) || !IsRigid(p.Rbc, p.Tbc))
                    return "存在无效位姿，请检查角点和末端数据";
                if (p.CamIdx != first.CamIdx || (p.Serial != "" && serial != "" && p.Serial != serial))
                    return "同一批次只能使用一台相机";
                if (p.Scene != "" && p.Scene != scene) return "记录的安装方式与当前选择不同";
                if (p.Frame != "" && frame != "" && frame != p.Frame) return "不能混用不同末端坐标系或工具偏移";
                if (p.Serial != "") serial = p.Serial;
                if (p.Frame != "") frame = p.Frame;
                if (p.BoardCols != first.BoardCols || p.BoardRows != first.BoardRows ||
                    Math.Abs(p.SquareMm - first.SquareMm) > 1e-7)
                    return "标定板参数不一致，请分批求解";
                if (p.Corners != null)
                {
                    if (p.Corners.Length != p.BoardCols * p.BoardRows || !Finite(p.SquareMm) || p.SquareMm <= 0)
                        return "角点数量或格距无效";
                    foreach (var c in p.Corners) if (!Finite(c.X) || !Finite(c.Y)) return "角点数据无效";
                }
                var rot = new double[3,3];
                RelativeMotion(first.Rfb, first.Tfb, p.Rfb, p.Tfb, rot, new double[3]);
                var axis = new double[3];
                RToRodrigues(rot, axis);
                axes.Add(axis);
                double norm = Dot(axis, axis);
                if (norm > span) { major = axis; span = norm; }
            }
            // 相对旋转向量在主轴正交平面上的分量。剔除纯平移、同轴和近退化运动。
            if (span > 0)
                foreach (var a in axes)
                    second = Math.Max(second, Dot(a,a) - Math.Pow(Dot(major,a),2) / span);
            if (second < Math.Pow(Math.PI / 180, 2))
                return "旋转方向不足，请增加绕不同轴倾斜的位姿（次方向至少 1°）";
            return null;
        }

        private static double Dot(double[] a, double[] b)
        {
            double v = 0;
            for (int i = 0; i < a.Length; i++) v += a[i]*b[i];
            return v;
        }

        // 在副本上统一用选定的相机模型重新解板位姿，保留原始记录。
        public static List<HandEyePoseRecord> Prepare(List<HandEyePoseRecord> poses, Mat k, Mat d)
        {
            var prepared = new List<HandEyePoseRecord>();
            foreach (var pose in poses)
            {
                var p = pose.Copy();
                if (p.Corners != null && k != null && !k.Empty() &&
                    !FitBoard(p.Corners, p.BoardCols, p.BoardRows, p.SquareMm, k, d, out p.Rbc, out p.Tbc))
                    throw new InvalidDataException("角点无法反解有效板位姿，请检查内参与格距");
                prepared.Add(p);
            }
            return prepared;
        }

        // 对每个板角点，比较 A X C（眼在手）或 A^-1 X C（眼在手外）变换后的三维位置。
        // 刚体变换是仿射的，平方距离仅含二次项。四个等权点精确匹配规则网格的均值和协方差。
        private static double[] GridPositions(string scene, List<HandEyePoseRecord> poses, double[,] r, double[] t)
        {
            var w = new double[12 * poses.Count];
            int index = 0;
            foreach (var p in poses)
            {
                double[,] ar = p.Rfb;
                double[] at = p.Tfb;
                if (scene == CaseEyeToHand)
                {
                    ar = new double[3,3]; at = new double[3];
                    RigidInvert(p.Rfb, p.Tfb, ar, at);
                }
                var tmp = new double[3,3]; var tt = new double[3];
                var wr = new double[3,3]; var wt = new double[3];
                Compose(ar, at, r, t, tmp, tt);
                Compose(tmp, tt, p.Rbc, p.Tbc, wr, wt);
                int nx = p.BoardCols, ny = p.BoardRows;
                if (nx < 2 || ny < 2 || p.SquareMm <= 0) throw new InvalidDataException("整板评估需要板尺寸和格距");
                for (int j = 0; j < 4; j++)
                {
                    double x = p.SquareMm * ((nx-1)*0.5 + ((j&1)==0 ? -1 : 1)*Math.Sqrt((nx*nx-1)/12.0));
                    double y = p.SquareMm * ((ny-1)*0.5 + (j<2 ? -1 : 1)*Math.Sqrt((ny*ny-1)/12.0));
                    for (int axis = 0; axis < 3; axis++)
                        w[index++] = wt[axis] + wr[axis,0]*x + wr[axis,1]*y;
                }
            }
            return w;
        }

        private static double[] GridResidual(string scene, List<HandEyePoseRecord> poses, double[,] r, double[] t)
        {
            var w = GridPositions(scene, poses, r, t);
            for (int i = 0; i < 12; i++)
            {
                double sum = 0;
                for (int j = i; j < w.Length; j += 12) sum += w[j];
                for (int j = i; j < w.Length; j += 12) w[j] -= sum / poses.Count;
            }
            return w;
        }

        private static void Step(double[,] r, double[] t, double[] delta, out double[,] nextR, out double[] nextT)
        {
            var local = new double[3,3];
            RodriguesToR(delta, local);
            nextR = new double[3,3];
            MulMat3(local, r, nextR);
            nextT = new[] { t[0]+delta[3], t[1]+delta[4], t[2]+delta[5] };
        }

        private static void RefineGrid(string scene, List<HandEyePoseRecord> poses, HandEyeResult result)
        {
            var e = GridResidual(scene, poses, result.R, result.T);
            double cost = Dot(e,e), damping = 1e-4;
            for (int iter = 0; iter < 60 && cost > 1e-20; iter++)
            {
                var jac = new double[6][];
                var h = new double[6,6]; var rhs = new double[6];
                double[,] r; double[] t;
                for (int i = 0; i < 6; i++)
                {
                    var d = new double[6];
                    double step = i < 3 ? 1e-6 : 1e-4;
                    d[i] = step;
                    Step(result.R, result.T, d, out r, out t);
                    var plus = GridResidual(scene, poses, r, t);
                    d[i] = -step;
                    Step(result.R, result.T, d, out r, out t);
                    var minus = GridResidual(scene, poses, r, t);
                    for (int j = 0; j < e.Length; j++) plus[j] = (plus[j]-minus[j])/(2*step);
                    jac[i] = plus;
                    rhs[i] = -Dot(e,plus);
                    for (int j = 0; j <= i; j++) h[i,j] = h[j,i] = Dot(plus,jac[j]);
                    h[i,i] *= 1 + damping;
                }
                var delta = new double[6];
                if (!SolveLinear(h, rhs, delta)) throw new InvalidDataException("位姿分布不足，三维精化失败");
                Step(result.R, result.T, delta, out r, out t);
                var trial = GridResidual(scene, poses, r, t);
                double next = Dot(trial,trial);
                if (next < cost)
                {
                    result.R = r; result.T = t; e = trial;
                    if (cost - next < cost * 1e-12) break;
                    cost = next;
                    damping *= 0.25;
                }
                else if ((damping *= 8) > 1e7) break;
            }
            ComputeResidual(scene, poses, result);
            result.ReprojectionRmsPx = -1; // 先前的像素 RMS 对新变换不再适用
        }

        public enum Objective { Space, Pixels, Closed }
        public class Evaluation
        {
            public HandEyeResult Result;
            public string Report;
            public List<double> Residuals;
            public List<double> Holdout = new List<double>();
            internal readonly List<HandEyeResult> LeaveOneOut = new List<HandEyeResult>();
        }

        private static HandEyeResult Fit(string scene, List<HandEyePoseRecord> poses, Mat k, Mat d,
            int method, Objective mode, out string report)
        {
            string problem = CheckPoses(scene, poses);
            if (problem != null) throw new InvalidDataException(problem);
            bool pixels = mode == Objective.Pixels;
            HandEyeResult result;
            report = MethodDisplayName(method);
            if (method == MethodAuto)
                result = SolveBest(scene, poses, k, d, k, d, pixels, out method, out report);
            else
            {
                result = Solve(scene, poses, method);
                if (pixels && result.Valid) JointRefine(scene, poses, k, d, k, d, result, out report);
            }
            if (!result.Valid) throw new InvalidDataException("闭式解无效，请检查位姿分布和算法");
            if (pixels && result.ReprojectionRmsPx < 0) throw new InvalidDataException("像素精化失败，请检查角点及相机内参。"+report);
            if (mode == Objective.Space) RefineGrid(scene, poses, result);
            if (poses[0].BoardCols > 1)
            {
                var e = GridResidual(scene, poses, result.R, result.T);
                result.GridRms = Math.Sqrt(Dot(e,e)/(4*poses.Count));
                if (!Finite(result.GridRms)) throw new InvalidDataException("整板偏差无效");
            }
            result.Camera = poses[0].CamIdx;
            foreach (var p in poses)
            {
                if (p.Frame != "") result.Frame = p.Frame;
                if (p.Serial != "") result.Serial = p.Serial;
            }
            return result;
        }

        public static Evaluation Evaluate(string scene, List<HandEyePoseRecord> input, Mat k, Mat d,
            int method, Objective mode, bool validate, IProgress<int> progress)
        {
            if (input.Exists(p => p.Scene == "") && input.Exists(p => p.Scene != ""))
                throw new InvalidDataException("旧记录的场景与工具未知，请将新旧批次分开复算");
            var poses = Prepare(input, k, d);
            var run = new Evaluation();
            var result = run.Result = Fit(scene, poses, k, d, method, mode, out run.Report);
            run.Residuals = PerPoseResiduals(scene, poses, result);
            if (!validate || poses.Count < 5 || result.GridRms < 0) return run;
            double total = 0;
            for (int i = 0; i < poses.Count; i++)
            {
                var training = new List<HandEyePoseRecord>(poses);
                training.RemoveAt(i);
                string ignored;
                try
                {
                    var fit = Fit(scene, training, k, d, method, mode, out ignored);
                    var w = GridPositions(scene, poses, fit.R, fit.T);
                    double sq = 0;
                    for (int j = 0; j < 12; j++)
                    {
                        double sum = 0;
                        for (int n = 0; n < poses.Count; n++) if (n != i) sum += w[n*12+j];
                        double error = w[i*12+j] - sum/training.Count;
                        sq += error * error;
                    }
                    if (!Finite(sq)) throw new InvalidDataException("验证残差无效");
                    run.Holdout.Add(Math.Sqrt(sq/4));
                    run.LeaveOneOut.Add(fit);
                    total += sq/4;
                }
                catch (InvalidDataException ex)
                {
                    run.Report += "\r\n留一验证不完整，第 " + (i+1) + " 个有效位姿留出后 " + ex.Message;
                    run.Holdout.Clear();
                    run.LeaveOneOut.Clear();
                    return run;
                }
                if (progress != null) progress.Report(i+1);
            }
            result.HoldoutRms = Math.Sqrt(total/poses.Count);
            return run;
        }

        // 独立参考点必须来自标定以外的测量，单位 mm，角度为动轴 XYZ 度。
        public static string CheckReference(HandEyeResult result, string path)
        {
            int n = 0, worst = 0;
            double sum = 0, max = -1;
            using (var reader = File.OpenText(path))
            {
                if (reader.ReadLine() != "Xc,Yc,Zc,Xb,Yb,Zb,X,Y,Z,A,B,C")
                    throw new InvalidDataException("表头应为 Xc,Yc,Zc,Xb,Yb,Zb,X,Y,Z,A,B,C");
                string line;
                while ((line = reader.ReadLine()) != null)
                {
                    var cells = line.Split(',');
                    var v = new double[12];
                    if (cells.Length != 12) throw new InvalidDataException("第 " + (n+2) + " 行应为 12 列");
                    for (int j = 0; j < 12; j++)
                        if (!double.TryParse(cells[j], NumberStyles.Float, CultureInfo.InvariantCulture, out v[j]) || !Finite(v[j]))
                            throw new InvalidDataException("第 " + (n+2) + " 行数值无效");
                    double[] p = new double[3];
                    TransformPoint(result.R, result.T, v, p);
                    if (result.CaseType == CaseEyeInHand)
                    {
                        var r = new double[3,3];
                        EulerToR(v[9],v[10],v[11],r);
                        var b = new double[3];
                        TransformPoint(r,new[]{v[6],v[7],v[8]},p,b);
                        p = b;
                    }
                    for (int i = 0; i < 3; i++) p[i] -= v[i+3];
                    double distance = Math.Sqrt(Dot(p,p));
                    sum += distance*distance;
                    if (!Finite(sum)) throw new InvalidDataException("参考点误差溢出");
                    n++;
                    if (distance > max) { max = distance; worst = n+1; }
                }
            }
            if (n == 0) throw new InvalidDataException("未提供独立参考点");
            return string.Format("{0} 点   RMS {1:G8} mm   最大 {2:G8} mm（第 {3} 行）\r\n{4}，未计参考仪器不确定度",
                n, Math.Sqrt(sum/n), max, worst, max <= TargetMm ? "样本均在目标内" : "样本超出 0.0001 mm");
        }
    }
}
