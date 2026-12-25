using System;
using System.Collections.Generic;
using OpenCvSharp;

namespace CupDimpleStereo
{
    /// <summary>
    /// 手眼标定位姿记录:一个机器人位姿(用户录入) + 该位姿下相机拍标定板解出的板位姿。
    /// 约定:所有变换均为 P_dst = R·P_src + t。
    /// </summary>
    public class HandEyePoseRecord
    {
        public double[,] Rbc = new double[3, 3];  // 板在相机系(SolvePnP 解出): P_cam = Rbc·P_board + tbc
        public double[] Tbc = new double[3];
        public double[,] Rfb = new double[3, 3];  // 法兰在基座系(用户录入): P_base = Rfb·P_flange + tfb
        public double[] Tfb = new double[3];
        public bool BoardFound = true;
        public DateTime Time = DateTime.Now;
        // ch: 联合非线性精化用:角点像素坐标 + 板参数 + 采集相机(0=左,1=右)
        public Point2f[] Corners = null;
        public int BoardCols = 0;
        public int BoardRows = 0;
        public double SquareMm;
        public string ImageFile = "";
        public string Scene = "";
        public string Frame = "";
        public string Serial = "";
        public HandEyePoseRecord Copy() { return (HandEyePoseRecord)MemberwiseClone(); }
        public int CamIdx = 0;
    }

    /// <summary>
    /// 手眼标定结果:X 为所求刚体变换。
    /// 眼在手: X = T_cam→flange(相机在法兰系);眼在手外: X = T_cam→base(相机在基座系)。
    /// </summary>
    public class HandEyeResult
    {
        public string CaseType = "";
        public double[,] R = new double[3, 3];
        public double[] T = new double[3];
        public double ResidualMm = -1;   // 平移残差标准差(mm)
        public double MaxAngleDeg = -1;  // 旋转残差最大角度(deg)
        public double ReprojectionRmsPx = -1; // 联合非线性精化后的重投影RMS(px),未精化为-1
        public int Camera = -1;
        public string Frame = "", Serial = "", Source = "";
        public double GridRms = -1, HoldoutRms = -1;
        public bool Valid = false;
        internal double[] PixelParameters; // 联合精化收敛点，仅用于组合初筛
    }

    /// <summary>
    /// 手眼标定(两种情形):
    ///   eye_in_hand (相机在臂端):  W = A_i·X·C_i  恒成立 → 解 X = T_cam→flange
    ///   eye_to_hand (相机在架上):  X·C_i = A_i·Y 恒成立 → 解 X = T_cam→base
    /// 其中 A_i = T_flange→base(录入), C_i = T_board→cam(SolvePnP)。
    /// 两者都可化为 AX=XB,统一用 OpenCV CalibrateHandEye(TSAI)求解。
    /// </summary>
    public static partial class HandEyeCalibrator
    {
        public const string CaseEyeInHand = "eye_in_hand";
        public const string CaseEyeToHand = "eye_to_hand";

        #region 基础矩阵运算(3x3 双精度,纯 C#)

        // ch: 欧拉角(deg)→ 旋转矩阵。
        // 约定与用户正解程序一致:动轴 XYZ(等价于定轴 ZYX),即 R = Rx(a)·Ry(b)·Rz(c)。
        // a 绕 X、b 绕 Y、c 绕 Z,依次绕"当前(动)轴"旋转。
        public static void EulerToR(double aDeg, double bDeg, double cDeg, double[,] R)
        {
            double a = aDeg * Math.PI / 180.0;
            double b = bDeg * Math.PI / 180.0;
            double c = cDeg * Math.PI / 180.0;
            double ca = Math.Cos(a), sa = Math.Sin(a);
            double cb = Math.Cos(b), sb = Math.Sin(b);
            double cc = Math.Cos(c), sc = Math.Sin(c);
            // R = Rx·Ry·Rz
            R[0, 0] = cb * cc; R[0, 1] = -cb * sc; R[0, 2] = sb;
            R[1, 0] = sa * sb * cc + ca * sc; R[1, 1] = -sa * sb * sc + ca * cc; R[1, 2] = -sa * cb;
            R[2, 0] = -ca * sb * cc + sa * sc; R[2, 1] = ca * sb * sc + sa * cc; R[2, 2] = ca * cb;
        }

        // ch: 旋转矩阵 → 动轴XYZ 欧拉角(deg),用于显示
        public static void RToEuler(double[,] R, out double aDeg, out double bDeg, out double cDeg)
        {
            double sb = Math.Max(-1.0, Math.Min(1.0, R[0, 2]));
            double b = Math.Asin(sb);
            double cb = Math.Cos(b);
            double a, c;
            if (Math.Abs(cb) > 1e-12)
            {
                a = Math.Atan2(-R[1, 2], R[2, 2]);
                c = Math.Atan2(-R[0, 1], R[0, 0]);
            }
            else
            {
                a = 0;
                c = Math.Atan2(R[1, 0], R[1, 1]);
            }
            aDeg = a * 180.0 / Math.PI;
            bDeg = b * 180.0 / Math.PI;
            cDeg = c * 180.0 / Math.PI;
        }

        // ch: 矩阵乘法 out = A·B(3x3)
        public static void MulMat3(double[,] A, double[,] B, double[,] result)
        {
            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                {
                    double s = 0;
                    for (int k = 0; k < 3; k++)
                    {
                        s += A[i, k] * B[k, j];
                    }
                    result[i, j] = s;
                }
            }
        }

        // ch: 矩阵乘向量 out = A·v
        public static void MulMat3Vec(double[,] A, double[] v, double[] result)
        {
            for (int i = 0; i < 3; i++)
            {
                result[i] = A[i, 0] * v[0] + A[i, 1] * v[1] + A[i, 2] * v[2];
            }
        }

        // ch: 刚体变换求逆: (R,t)⁻¹ = (Rᵀ, −Rᵀ·t)
        public static void RigidInvert(double[,] R, double[] t, double[,] Ri, double[] ti)
        {
            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                {
                    Ri[i, j] = R[j, i];
                }
            }
            double[] rt = new double[3];
            MulMat3Vec(Ri, t, rt);
            ti[0] = -rt[0];
            ti[1] = -rt[1];
            ti[2] = -rt[2];
        }

        // ch: 刚体变换复合: out = (R1,t1)∘(R2,t2): P = R1·(R2·P + t2) + t1
        public static void Compose(double[,] R1, double[] t1, double[,] R2, double[] t2, double[,] Ro, double[] to)
        {
            MulMat3(R1, R2, Ro);
            double[] r1t2 = new double[3];
            MulMat3Vec(R1, t2, r1t2);
            to[0] = r1t2[0] + t1[0];
            to[1] = r1t2[1] + t1[1];
            to[2] = r1t2[2] + t1[2];
        }

        // ch: 点变换 P_out = R·P_in + t
        public static void TransformPoint(double[,] R, double[] t, double[] p, double[] result)
        {
            MulMat3Vec(R, p, result);
            result[0] += t[0];
            result[1] += t[1];
            result[2] += t[2];
        }

        // ch: 相对运动: 从位姿1到位姿2(运动后点坐标): P2 = R21·P1 + t21
        public static void RelativeMotion(double[,] R1, double[] t1, double[,] R2, double[] t2, double[,] R21, double[] t21)
        {
            double[,] R1i = new double[3, 3];
            double[] t1i = new double[3];
            RigidInvert(R1, t1, R1i, t1i);
            Compose(R2, t2, R1i, t1i, R21, t21);
        }

        // ch: 旋转角度差(deg): trace 法
        public static double RotationAngleDeg(double[,] R)
        {
            double tr = R[0, 0] + R[1, 1] + R[2, 2];
            tr = Math.Max(-1.0, Math.Min(3.0, tr));
            return Math.Acos((tr - 1.0) / 2.0) * 180.0 / Math.PI;
        }

        #endregion

        #region SolvePnP:板在相机系位姿

        // ch: 由灰度图求标定板在相机系的位姿(SolvePnP, 板角点三维坐标单位 = squareMm);
        //     cornersOut 输出亚像素精化后的角点像素坐标(联合精化用)
        public static bool BoardPoseInCamera(Mat gray, int cols, int rows, double squareMm,
            Mat K, Mat D, out double[,] Rbc, out double[] tbc, out Point2f[] cornersOut)
        {
            Rbc = new double[3, 3];
            tbc = new double[3];
            cornersOut = null;
            Point2f[] corners;
            if (!StereoCalibrator.FindBoard(gray, cols, rows, out corners))
            {
                return false;
            }
            // ch: FindChessboardCornersSB 已输出高精度角点,这里直接沿用
            cornersOut = corners;
            return FitBoard(corners, cols, rows, squareMm, K, D, out Rbc, out tbc);
        }

        public static bool FitBoard(Point2f[] corners, int cols, int rows, double squareMm,
            Mat K, Mat D, out double[,] Rbc, out double[] tbc)
        {
            Rbc = new double[3, 3];
            tbc = new double[3];
            if (corners == null || cols < 3 || rows < 3 || corners.Length != cols * rows ||
                !Finite(squareMm) || squareMm <= 0) return false;
            if (K == null || K.Rows != 3 || K.Cols != 3 || K.Type() != MatType.CV_64FC1 ||
                !(K.Get<double>(0,0) > 0) || !(K.Get<double>(1,1) > 0)) return false;
            if (D != null && !D.Empty() && D.Type() != MatType.CV_64FC1) return false;
            foreach (Point2f c in corners) if (!Finite(c.X) || !Finite(c.Y)) return false;
            // 单位网格避免 Point3f 舍入实际格距。仅对最终平移乘以格距。
            List<Point3f> objPts = new List<Point3f>();
            for (int i = 0; i < rows; i++)
            {
                for (int j = 0; j < cols; j++)
                {
                    objPts.Add(new Point3f(j, i, 0));
                }
            }
            List<Point2f> imgPts = new List<Point2f>(corners);

            double[,] Karr = MatToDouble2D(K);
            double[] Darr = D == null ? new double[5] : MatToDouble1D(D);
            double[] rvec = null;
            double[] tvec = null;
            Cv2.SolvePnP(objPts, imgPts, Karr, Darr, ref rvec, ref tvec, false, SolvePnPMethod.Iterative);
            if (rvec == null || tvec == null)
            {
                return false;
            }
            double[,] jac;
            Cv2.Rodrigues(rvec, out Rbc, out jac);
            for (int i = 0; i < 3; i++) tbc[i] = tvec[i] * squareMm;
            // 平面上最小深度在矩形顶点取得。
            double minDepth = tbc[2] + squareMm * (Math.Min(0,Rbc[2,0]*(cols-1)) + Math.Min(0,Rbc[2,1]*(rows-1)));
            return minDepth > 0 && IsRigid(Rbc, tbc);
        }

        private static double[,] MatToDouble2D(Mat m)
        {
            double[,] a = new double[m.Rows, m.Cols];
            for (int i = 0; i < m.Rows; i++)
            {
                for (int j = 0; j < m.Cols; j++)
                {
                    a[i, j] = m.Get<double>(i, j);
                }
            }
            return a;
        }

        private static double[] MatToDouble1D(Mat m)
        {
            int n = m.Cols * m.Rows;
            double[] a = new double[n];
            for (int i = 0; i < n; i++)
            {
                a[i] = m.Get<double>(i / m.Cols, i % m.Cols);
            }
            return a;
        }

        #endregion

        #region 手眼求解

        // ch: 求解方法编号 → OpenCV 枚举(0=TSAI 1=PARK 2=HORAUD 3=ANDREFF 4=DANIILIDIS)
        public const int MethodTsai = 0;
        public const int MethodPark = 1;
        public const int MethodHoraud = 2;
        public const int MethodAndreff = 3;
        public const int MethodDaniilidis = 4;
        public const int MethodAuto = 5;       // 全部闭式算法分别求解/精化,再选最优

        public static string MethodDisplayName(int methodIdx)
        {
            switch (methodIdx)
            {
                case MethodPark: return "PARK";
                case MethodHoraud: return "HORAUD";
                case MethodAndreff: return "ANDREFF";
                case MethodDaniilidis: return "DANIILIDIS";
                case MethodAuto: return "自动多初值";
                default: return "TSAI";
            }
        }

        private static HandEyeCalibrationMethod ToMethod(int methodIdx)
        {
            switch (methodIdx)
            {
                case MethodPark: return HandEyeCalibrationMethod.PARK;
                case MethodHoraud: return HandEyeCalibrationMethod.HORAUD;
                case MethodAndreff: return HandEyeCalibrationMethod.ANDREFF;
                case MethodDaniilidis: return HandEyeCalibrationMethod.DANIILIDIS;
                default: return HandEyeCalibrationMethod.TSAI;
            }
        }

        /// <summary>
        /// 求解手眼变换(TSAI,兼容旧调用)。
        /// </summary>
        public static HandEyeResult Solve(string caseType, List<HandEyePoseRecord> records)
        {
            return Solve(caseType, records, MethodTsai);
        }

        /// <summary>
        /// 求解手眼变换,可选求解方法。
        /// eye_in_hand:  输入 A_i = T_flange→base、C_i = T_board→cam → 输出 X = T_cam→flange
        /// eye_to_hand:  输入同上 → 输出 X = T_cam→base
        /// 两种情形统一化为 AX=XB 后用 OpenCV CalibrateHandEye 求解。
        /// </summary>
        public static HandEyeResult Solve(string caseType, List<HandEyePoseRecord> records, int methodIdx)
        {
            HandEyeResult res = new HandEyeResult();
            res.CaseType = caseType;
            int n = records.Count;
            if (n < 4 || CheckPoses(caseType, records) != null)
            {
                return res; // 至少 4 个位姿(TSAI 建议 ≥3 次运动)
            }

            List<Mat> rA = new List<Mat>();
            List<Mat> tA = new List<Mat>();
            List<Mat> rB = new List<Mat>();
            List<Mat> tB = new List<Mat>();
            try
            {
                for (int i = 0; i < n; i++)
                {
                    HandEyePoseRecord rec = records[i];
                    double[,] Rg2b = new double[3, 3];
                    double[] tg2b = new double[3];
                    if (caseType == CaseEyeInHand)
                    {
                        // gripper2base = A_i = T_flange→base
                        Rg2b = rec.Rfb;
                        tg2b = rec.Tfb;
                    }
                    else
                    {
                        // gripper2base = A_i⁻¹ = T_base→flange(见文件头推导)
                        RigidInvert(rec.Rfb, rec.Tfb, Rg2b, tg2b);
                    }
                    rA.Add(DoubleToMat(Rg2b));
                    tA.Add(VecToMat(tg2b));
                    rB.Add(DoubleToMat(rec.Rbc));   // target2cam = C_i = T_board→cam
                    tB.Add(VecToMat(rec.Tbc));
                }

                using (Mat mR = new Mat())
                using (Mat mT = new Mat())
                {
                    Cv2.CalibrateHandEye(rA, tA, rB, tB, mR, mT, ToMethod(methodIdx));
                    if (mR.Empty() || mT.Empty()) return res;
                    res.R = MatToDouble2D(mR);
                    res.T = MatToDouble1D(mT);
                    if (!IsRigid(res.R, res.T)) return res;
                }
            }
            finally
            {
                foreach (var list in new[] { rA, tA, rB, tB })
                    foreach (Mat mat in list) mat.Dispose();
            }

            // 用定义式验证并算残差
            ComputeResidual(caseType, records, res);
            res.Valid = Finite(res.ResidualMm) && Finite(res.MaxAngleDeg);
            return res;
        }

        /// <summary>
        /// 多初值求解:依次使用全部 OpenCV 手眼算法生成初值。
        /// refine=true 时,每个初值都独立做联合非线性精化,按精化后的重投影 RMS(px) 选最优;
        /// refine=false 时,按闭式解的链残差 σ(mm) 选最优。
        /// 这是候选初值/局部极小值中的最优,不声称数学上的严格全局最优。
        /// 某个算法失败不会中断其它算法;若精化不可用,回退到闭式解残差比较。
        /// </summary>
        public static HandEyeResult SolveBest(string caseType, List<HandEyePoseRecord> records,
            Mat K1, Mat D1, Mat K2, Mat D2, bool refine, out int bestMethod, out string report)
        {
            System.Text.StringBuilder sb = new System.Text.StringBuilder();
            HandEyeResult best = null;
            bestMethod = -1;
            double bestScore = double.MaxValue;
            bool bestRefined = false;

            for (int method = MethodTsai; method <= MethodDaniilidis; method++)
            {
                string name = MethodDisplayName(method);
                try
                {
                    HandEyeResult candidate = Solve(caseType, records, method);
                    if (!candidate.Valid)
                    {
                        sb.AppendLine(name + ": 闭式求解无效");
                        continue;
                    }

                    double initialMm = candidate.ResidualMm;
                    bool refined = false;
                    string refineReport = "";
                    if (refine)
                    {
                        refined = JointRefine(caseType, records, K1, D1, K2, D2, candidate, out refineReport);
                    }

                    // 精化结果必须按 LM 实际优化的重投影误差比较,不能混用 mm 与 px。
                    // 若所有初值都无法精化,则统一回退到闭式解的链残差(mm)。
                    double score = refined ? candidate.ReprojectionRmsPx : candidate.ResidualMm;
                    if (double.IsNaN(score) || double.IsInfinity(score) || score < 0)
                    {
                        sb.AppendLine(name + ": 结果包含无效残差,已跳过");
                        continue;
                    }

                    if (refined)
                    {
                        sb.AppendLine(string.Format(
                            "{0}: 初值σ={1:0.000000}mm; {2}; 精化后σ={3:0.000000}mm",
                            name, initialMm, refineReport, candidate.ResidualMm));
                    }
                    else if (refine)
                    {
                        sb.AppendLine(string.Format("{0}: 初值σ={1:0.000000}mm; 精化未执行({2})",
                            name, initialMm, refineReport));
                    }
                    else
                    {
                        sb.AppendLine(string.Format("{0}: 链残差σ={1:0.000000}mm, 最大角={2:0.000000}deg",
                            name, candidate.ResidualMm, candidate.MaxAngleDeg));
                    }

                    // 有任何成功精化的候选后,未精化候选不再与它们混排。
                    bool better = best == null
                        || (refined && !bestRefined)
                        || (refined == bestRefined && score < bestScore);
                    if (better)
                    {
                        best = candidate;
                        bestMethod = method;
                        bestScore = score;
                        bestRefined = refined;
                    }
                }
                catch (Exception ex)
                {
                    sb.AppendLine(name + ": 求解异常,已跳过(" + ex.Message + ")");
                }
            }

            if (best == null)
            {
                sb.AppendLine("所有算法均未得到有效结果");
                report = sb.ToString();
                HandEyeResult invalid = new HandEyeResult();
                invalid.CaseType = caseType;
                return invalid;
            }

            sb.AppendLine(string.Format("选择 {0} 初值; 最优{1}={2:0.000000}{3}",
                MethodDisplayName(bestMethod), bestRefined ? "重投影RMS" : "链残差σ",
                bestScore, bestRefined ? "px" : "mm"));
            report = sb.ToString();
            return best;
        }

        // ch: 残差:按定义式反推常数位姿,统计平移散布(σ, mm)与旋转散布(最大角, deg)
        private static void ComputeResidual(string caseType, List<HandEyePoseRecord> records, HandEyeResult res)
        {
            int n = records.Count;
            List<double[,]> constR = new List<double[,]>();
            List<double[]> constT = new List<double[]>();
            for (int i = 0; i < n; i++)
            {
                HandEyePoseRecord rec = records[i];
                double[,] Wr = new double[3, 3];
                double[] Wt = new double[3];
                if (caseType == CaseEyeInHand)
                {
                    // W = A_i·X·C_i (板在基座系)
                    double[,] tmpR = new double[3, 3];
                    double[] tmpT = new double[3];
                    Compose(rec.Rfb, rec.Tfb, res.R, res.T, tmpR, tmpT);
                    Compose(tmpR, tmpT, rec.Rbc, rec.Tbc, Wr, Wt);
                }
                else
                {
                    // Y = A_i⁻¹·X·C_i (板在法兰系)
                    double[,] tmpR = new double[3, 3];
                    double[] tmpT = new double[3];
                    Compose(res.R, res.T, rec.Rbc, rec.Tbc, tmpR, tmpT);
                    double[,] Ai = new double[3, 3];
                    double[] ati = new double[3];
                    RigidInvert(rec.Rfb, rec.Tfb, Ai, ati);
                    Compose(Ai, ati, tmpR, tmpT, Wr, Wt);
                }
                constR.Add(Wr);
                constT.Add(Wt);
            }
            // 平移均值与标准差
            double[] meanT = new double[3];
            for (int i = 0; i < n; i++)
            {
                meanT[0] += constT[i][0];
                meanT[1] += constT[i][1];
                meanT[2] += constT[i][2];
            }
            meanT[0] /= n; meanT[1] /= n; meanT[2] /= n;
            double var = 0;
            for (int i = 0; i < n; i++)
            {
                double dx = constT[i][0] - meanT[0];
                double dy = constT[i][1] - meanT[1];
                double dz = constT[i][2] - meanT[2];
                var += dx * dx + dy * dy + dz * dz;
            }
            res.ResidualMm = Math.Sqrt(var / n);

            // 旋转残差:各 W_i 相对均值旋转的最大角
            double[,] meanR = new double[3, 3];
            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                {
                    double s = 0;
                    for (int k = 0; k < n; k++)
                    {
                        s += constR[k][i, j];
                    }
                    meanR[i, j] = s / n;
                }
            }
            // 均值旋转矩阵做正交化(SVD 最准,这里用 Gram-Schmidt 近似即可,仅用于显示)
            Orthonormalize(meanR);
            double maxAng = 0;
            for (int i = 0; i < n; i++)
            {
                double[,] diff = new double[3, 3];
                double[,] meanRi = new double[3, 3];
                double[] dummy = new double[3];
                RigidInvert(meanR, dummy, meanRi, dummy);
                MulMat3(constR[i], meanRi, diff);
                double ang = RotationAngleDeg(diff);
                if (ang > maxAng)
                {
                    maxAng = ang;
                }
            }
            res.MaxAngleDeg = maxAng;
        }

        // ch: Gram-Schmidt 正交化(仅用于残差显示)
        private static void Orthonormalize(double[,] R)
        {
            double[] c0 = { R[0, 0], R[1, 0], R[2, 0] };
            double[] c1 = { R[0, 1], R[1, 1], R[2, 1] };
            double[] c2 = { R[0, 2], R[1, 2], R[2, 2] };
            double n0 = Math.Sqrt(c0[0] * c0[0] + c0[1] * c0[1] + c0[2] * c0[2]);
            for (int k = 0; k < 3; k++) c0[k] /= n0;
            double d = c0[0] * c1[0] + c0[1] * c1[1] + c0[2] * c1[2];
            for (int k = 0; k < 3; k++) c1[k] -= d * c0[k];
            double n1 = Math.Sqrt(c1[0] * c1[0] + c1[1] * c1[1] + c1[2] * c1[2]);
            for (int k = 0; k < 3; k++) c1[k] /= n1;
            c2[0] = c0[1] * c1[2] - c0[2] * c1[1];
            c2[1] = c0[2] * c1[0] - c0[0] * c1[2];
            c2[2] = c0[0] * c1[1] - c0[1] * c1[0];
            R[0, 0] = c0[0]; R[1, 0] = c0[1]; R[2, 0] = c0[2];
            R[0, 1] = c1[0]; R[1, 1] = c1[1]; R[2, 1] = c1[2];
            R[0, 2] = c2[0]; R[1, 2] = c2[1]; R[2, 2] = c2[2];
        }

        private static Mat DoubleToMat(double[,] a)
        {
            Mat m = new Mat(3, 3, MatType.CV_64FC1);
            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                {
                    m.Set<double>(i, j, a[i, j]);
                }
            }
            return m;
        }

        private static Mat VecToMat(double[] v)
        {
            Mat m = new Mat(3, 1, MatType.CV_64FC1);
            m.Set<double>(0, 0, v[0]);
            m.Set<double>(1, 0, v[1]);
            m.Set<double>(2, 0, v[2]);
            return m;
        }

        // ch: 逐位姿链偏差(mm),与总残差同口径;未找到板的记录为 -1
        public static List<double> PerPoseResiduals(string caseType, List<HandEyePoseRecord> records, HandEyeResult res)
        {
            List<double> devs = new List<double>();
            List<double[]> constT = new List<double[]>();
            foreach (HandEyePoseRecord rec in records)
            {
                if (!rec.BoardFound)
                {
                    constT.Add(null);
                    continue;
                }
                double[,] wr = new double[3, 3];
                double[] wt = new double[3];
                double[,] t1 = new double[3, 3];
                double[] t1t = new double[3];
                if (caseType == CaseEyeInHand)
                {
                    Compose(rec.Rfb, rec.Tfb, res.R, res.T, t1, t1t);
                    Compose(t1, t1t, rec.Rbc, rec.Tbc, wr, wt);
                }
                else
                {
                    Compose(res.R, res.T, rec.Rbc, rec.Tbc, t1, t1t);
                    double[,] Ai = new double[3, 3];
                    double[] ati = new double[3];
                    RigidInvert(rec.Rfb, rec.Tfb, Ai, ati);
                    Compose(Ai, ati, t1, t1t, wr, wt);
                }
                constT.Add(wt);
            }
            double[] meanT = new double[3];
            int n = 0;
            foreach (double[] t in constT)
            {
                if (t == null) continue;
                meanT[0] += t[0]; meanT[1] += t[1]; meanT[2] += t[2];
                n++;
            }
            if (n == 0)
            {
                for (int i = 0; i < records.Count; i++) devs.Add(-1);
                return devs;
            }
            meanT[0] /= n; meanT[1] /= n; meanT[2] /= n;
            foreach (double[] t in constT)
            {
                if (t == null)
                {
                    devs.Add(-1);
                    continue;
                }
                devs.Add(Math.Sqrt(
                    Math.Pow(t[0] - meanT[0], 2) +
                    Math.Pow(t[1] - meanT[1], 2) +
                    Math.Pow(t[2] - meanT[2], 2)));
            }
            return devs;
        }

        #endregion

        #region 联合非线性精化(最小化所有角点重投影误差,LM)

        // ch: 旋转向量 → 旋转矩阵(Rodrigues,纯 C#)
        public static void RodriguesToR(double[] r, double[,] R)
        {
            double th = Math.Sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
            if (th < 1e-12)
            {
                R[0, 0] = 1; R[0, 1] = 0; R[0, 2] = 0;
                R[1, 0] = 0; R[1, 1] = 1; R[1, 2] = 0;
                R[2, 0] = 0; R[2, 1] = 0; R[2, 2] = 1;
                return;
            }
            double x = r[0] / th, y = r[1] / th, z = r[2] / th;
            double c = Math.Cos(th), s = Math.Sin(th), C = 1.0 - c;
            R[0, 0] = x * x * C + c;     R[0, 1] = x * y * C - z * s; R[0, 2] = x * z * C + y * s;
            R[1, 0] = y * x * C + z * s; R[1, 1] = y * y * C + c;     R[1, 2] = y * z * C - x * s;
            R[2, 0] = z * x * C - y * s; R[2, 1] = z * y * C + x * s; R[2, 2] = z * z * C + c;
        }

        // ch: 旋转矩阵 → 旋转向量(Rodrigues 逆)
        public static void RToRodrigues(double[,] R, double[] r)
        {
            // 小角度用 atan2 保留一阶量；接近 π 时交给 OpenCV 从对角线恢复旋转轴。
            double x = R[2,1]-R[1,2], y = R[0,2]-R[2,0], z = R[1,0]-R[0,1];
            double sin2 = Math.Sqrt(x*x+y*y+z*z);
            double cos2 = R[0,0]+R[1,1]+R[2,2]-1;
            if (cos2 >= 0 || sin2 > 1e-5)
            {
                double factor = sin2 < 1e-14 ? 0.5 : Math.Atan2(sin2,cos2)/sin2;
                r[0] = factor*x; r[1] = factor*y; r[2] = factor*z;
                return;
            }
            using (Mat mat = DoubleToMat(R))
            using (Mat vec = new Mat())
            {
                Cv2.Rodrigues(mat, vec);
                Array.Copy(MatToDouble1D(vec), r, 3);
            }
        }

        // 不在角点循环中跨托管边界读取内参与畸变。
        private struct Projection
        {
            private readonly double fx, fy, cx, cy;
            private readonly double[] d;
            public Projection(Mat K, Mat D)
            {
                fx = K.Get<double>(0, 0); fy = K.Get<double>(1, 1);
                cx = K.Get<double>(0, 2); cy = K.Get<double>(1, 2);
                d = new double[12];
                if (D == null || D.Empty()) return;
                double[] coeff = MatToDouble1D(D);
                if (coeff.Length > d.Length) throw new ArgumentException("暂不支持倾斜传感器畸变模型");
                Array.Copy(coeff, d, coeff.Length);
            }

            public bool Project(double[] pc, out double u, out double v)
            {
                u = v = 0;
                if (pc[2] <= 1e-9) return false;
                double x = pc[0] / pc[2], y = pc[1] / pc[2], q = x*x + y*y;
                double radial = (1 + q*(d[0] + q*(d[1] + q*d[4]))) /
                                (1 + q*(d[5] + q*(d[6] + q*d[7])));
                u = fx * (x*radial + 2*d[2]*x*y + d[3]*(q+2*x*x) + q*(d[8]+q*d[9])) + cx;
                v = fy * (y*radial + d[2]*(q+2*y*y) + 2*d[3]*x*y + q*(d[10]+q*d[11])) + cy;
                return Finite(u) && Finite(v);
            }
        }

        private static bool ProjectPoint(Mat K, Mat D, double[] pc, out double u, out double v)
        {
            return new Projection(K, D).Project(pc, out u, out v);
        }

        // ch: 取某记录的相机内参(K1/D1 或 K2/D2),无效返回 null
        private static Mat GetRecordK(HandEyePoseRecord rec, Mat K1, Mat K2)
        {
            Mat K = rec.CamIdx == 1 ? K2 : K1;
            return (K != null && !K.Empty()) ? K : null;
        }

        // ch: 计算全部残差 r(每条 = 2×角点数)与重投影 RMS(px)
        //     变量 x[12] = [X旋转向量(3), X平移(3), W旋转向量(3), W平移(3)]
        //     眼在手: P_cam = X⁻¹·A⁻¹·W·P_b;  眼在手外: P_cam = X⁻¹·A·W·P_b
        private static void EvalResidual(string caseType, List<HandEyePoseRecord> recs,
            Mat K1, Mat D1, Mat K2, Mat D2, double[] x, double[] r, out double rmsPx)
        {
            int ignoredInvalidCount;
            EvalResidual(caseType, recs, K1, D1, K2, D2, x, r, out rmsPx, out ignoredInvalidCount);
        }

        // ch: 同时返回深度无效(位于相机后方或深度为0)的角点数,供精化入口/结果校验。
        private static void EvalResidual(string caseType, List<HandEyePoseRecord> recs,
            Mat K1, Mat D1, Mat K2, Mat D2, double[] x, double[] r, out double rmsPx,
            out int invalidCount)
        {
            double[,] XR = new double[3, 3];
            double[] Xr = { x[0], x[1], x[2] };
            RodriguesToR(Xr, XR);
            double[,] XiR = new double[3, 3];
            double[] XiT = new double[3];
            double[] Xt = { x[3], x[4], x[5] };
            RigidInvert(XR, Xt, XiR, XiT);
            double[,] WR = new double[3, 3];
            double[] Wr = { x[6], x[7], x[8] };
            RodriguesToR(Wr, WR);
            double[] Wt = { x[9], x[10], x[11] };

            int idx = 0;
            invalidCount = 0;
            double sumSq = 0;
            foreach (HandEyePoseRecord rec in recs)
            {
                Projection model = new Projection(GetRecordK(rec, K1, K2), rec.CamIdx == 1 ? D2 : D1);
                double[,] ar = rec.Rfb, tmp = new double[3,3], cr = new double[3,3];
                double[] at = rec.Tfb, tt = new double[3], ct = new double[3], pc = new double[3];
                if (caseType == CaseEyeInHand)
                {
                    ar = new double[3,3]; at = new double[3];
                    RigidInvert(rec.Rfb, rec.Tfb, ar, at);
                }
                Compose(XiR, XiT, ar, at, tmp, tt);
                Compose(tmp, tt, WR, Wt, cr, ct);
                for (int k = 0; k < rec.Corners.Length; k++)
                {
                    double bx = (k % rec.BoardCols) * rec.SquareMm;
                    double by = (k / rec.BoardCols) * rec.SquareMm;
                    for (int j = 0; j < 3; j++) pc[j] = cr[j,0]*bx + cr[j,1]*by + ct[j];
                    double u, v;
                    if (!model.Project(pc, out u, out v))
                    {
                        invalidCount++;
                        u = 1e9; v = 1e9;   // 仅用于拒绝无效试探步;入口和最终结果会显式判失败
                    }
                    Point2f o = rec.Corners[k];
                    r[idx] = u - o.X;
                    r[idx + 1] = v - o.Y;
                    sumSq += r[idx] * r[idx] + r[idx + 1] * r[idx + 1];
                    idx += 2;
                }
            }
            rmsPx = Math.Sqrt(sumSq / (idx / 2.0));
        }

        // ch: 线性方程组求解(高斯消元 + 列主元),返回是否成功
        private static bool SolveLinear(double[,] A, double[] b, double[] s)
        {
            int n = b.Length;
            for (int i = 0; i < n; i++)
            {
                // 选主元
                int piv = i;
                double maxv = Math.Abs(A[i, i]);
                for (int k = i + 1; k < n; k++)
                {
                    double v = Math.Abs(A[k, i]);
                    if (v > maxv) { maxv = v; piv = k; }
                }
                if (maxv < 1e-14)
                {
                    return false;
                }
                if (piv != i)
                {
                    for (int j = i; j < n; j++)
                    {
                        double t = A[i, j]; A[i, j] = A[piv, j]; A[piv, j] = t;
                    }
                    double tb = b[i]; b[i] = b[piv]; b[piv] = tb;
                }
                double d = A[i, i];
                for (int j = i; j < n; j++) A[i, j] /= d;
                b[i] /= d;
                for (int k = i + 1; k < n; k++)
                {
                    double f = A[k, i];
                    if (f == 0) continue;
                    for (int j = i; j < n; j++) A[k, j] -= f * A[i, j];
                    b[k] -= f * b[i];
                }
            }
            for (int i = n - 1; i >= 0; i--)
            {
                double t = b[i];
                for (int j = i + 1; j < n; j++) t -= A[i, j] * s[j];
                s[i] = t;
            }
            return true;
        }

        /// <summary>
        /// 联合非线性精化:以 AX=XB 解为初值,同时优化 X 与板位姿常数 W,
        /// 最小化所有位姿下全部角点的重投影误差(Levenberg-Marquardt)。
        /// 成功时更新 res.R/res.T/res.ResidualMm/res.MaxAngleDeg/res.ReprojectionRmsPx。
        /// 返回 false 表示数据不足、初值几何无效或最终结果无效,res 保持原值。
        /// </summary>
        public static bool JointRefine(string caseType, List<HandEyePoseRecord> records,
            Mat K1, Mat D1, Mat K2, Mat D2, HandEyeResult res, out string report)
        {
            report = "";
            List<HandEyePoseRecord> usable = new List<HandEyePoseRecord>();
            int totalCorners = 0;
            foreach (HandEyePoseRecord rec in records)
            {
                if (rec.Corners == null || rec.Corners.Length < 5) continue;
                if (rec.BoardCols <= 0 || rec.BoardRows <= 0 || rec.SquareMm <= 0) continue;
                if (GetRecordK(rec, K1, K2) == null) continue;
                usable.Add(rec);
                totalCorners += rec.Corners.Length;
            }
            if (usable.Count < 4 || usable.Count != records.Count || CheckPoses(caseType, usable) != null)
            {
                report = "无足够角点数据(旧记录未存角点,需重新采集;或缺少单目内参)";
                return false;
            }

            // ---- 初值:x0[12] = [X rvec, X t, W rvec, W t] ----
            double[] x0 = new double[12];
            double[] rx = new double[3];
            RToRodrigues(res.R, rx);
            x0[0] = rx[0]; x0[1] = rx[1]; x0[2] = rx[2];
            x0[3] = res.T[0]; x0[4] = res.T[1]; x0[5] = res.T[2];
            // W 初值:各 W_i 均值(W_i 与 ComputeResidual 相同定义)
            double[,] WR = new double[3, 3];
            double[] WT = new double[3];
            {
                int n = 0;
                for (int i = 0; i < usable.Count; i++)
                {
                    HandEyePoseRecord rec = usable[i];
                    double[,] wr = new double[3, 3];
                    double[] wt = new double[3];
                    double[,] t1 = new double[3, 3];
                    double[] t1t = new double[3];
                    if (caseType == CaseEyeInHand)
                    {
                        Compose(rec.Rfb, rec.Tfb, res.R, res.T, t1, t1t);
                        Compose(t1, t1t, rec.Rbc, rec.Tbc, wr, wt);
                    }
                    else
                    {
                        Compose(res.R, res.T, rec.Rbc, rec.Tbc, t1, t1t);
                        double[,] Ai = new double[3, 3];
                        double[] ati = new double[3];
                        RigidInvert(rec.Rfb, rec.Tfb, Ai, ati);
                        Compose(Ai, ati, t1, t1t, wr, wt);
                    }
                    for (int a = 0; a < 3; a++)
                    {
                        for (int b = 0; b < 3; b++) WR[a, b] += wr[a, b];
                        WT[a] += wt[a];
                    }
                    n++;
                }
                for (int a = 0; a < 3; a++)
                {
                    for (int b = 0; b < 3; b++) WR[a, b] /= n;
                    WT[a] /= n;
                }
                Orthonormalize(WR);
            }
            double[] wr0 = new double[3];
            RToRodrigues(WR, wr0);
            x0[6] = wr0[0]; x0[7] = wr0[1]; x0[8] = wr0[2];
            x0[9] = WT[0]; x0[10] = WT[1]; x0[11] = WT[2];

            // ---- LM 迭代 ----
            int m = totalCorners * 2;
            double[] r = new double[m];
            double preRms;
            int preInvalidCount;
            EvalResidual(caseType, usable, K1, D1, K2, D2, x0, r, out preRms, out preInvalidCount);
            if (preInvalidCount > 0)
            {
                report = string.Format("初值有 {0}/{1} 个角点位于相机后方或深度为0,已取消精化",
                    preInvalidCount, totalCorners);
                return false;
            }
            if (double.IsNaN(preRms) || double.IsInfinity(preRms))
            {
                report = "初值重投影残差不是有限数,已取消精化";
                return false;
            }
            double cost = 0;
            for (int i = 0; i < m; i++) cost += r[i] * r[i];
            cost *= 0.5;

            double[] x = (double[])x0.Clone();
            double lambda = 1e-3;
            int iters = 0;
            bool ok = true;
            double[,] J = new double[m, 12];
            for (int it = 0; it < 80; it++)
            {
                iters = it + 1;
                // 数值雅可比(中心差分)

                double[] rp = new double[m];
                double[] rm = new double[m];
                for (int p = 0; p < 12; p++)
                {
                    double h = (p % 6 < 3) ? 1e-6 : 1e-4;
                    double[] xp = (double[])x.Clone();
                    xp[p] += h;
                    double dummy1;
                    EvalResidual(caseType, usable, K1, D1, K2, D2, xp, rp, out dummy1);
                    double[] xm = (double[])x.Clone();
                    xm[p] -= h;
                    double dummy2;
                    EvalResidual(caseType, usable, K1, D1, K2, D2, xm, rm, out dummy2);
                    for (int i = 0; i < m; i++)
                    {
                        J[i, p] = (rp[i] - rm[i]) / (2.0 * h);
                    }
                }
                // 法方程 (JᵀJ + λ·diag)·δ = −Jᵀr
                double[,] A = new double[12, 12];
                double[] b = new double[12];
                for (int i = 0; i < m; i++)
                {
                    for (int p = 0; p < 12; p++)
                    {
                        double jip = J[i, p];
                        for (int q = p; q < 12; q++)
                        {
                            A[p, q] += jip * J[i, q];
                        }
                        b[p] -= jip * r[i];
                    }
                }
                for (int p = 0; p < 12; p++)
                {
                    for (int q = 0; q < p; q++) A[p, q] = A[q, p];
                    A[p, p] += lambda * (A[p, p] + 1e-6);
                }
                double[] delta = new double[12];
                if (!SolveLinear(A, b, delta))
                {
                    ok = false;
                    break;
                }
                double[] x1 = (double[])x.Clone();
                for (int p = 0; p < 12; p++) x1[p] += delta[p];
                double dummy3;
                double[] r1 = new double[m];
                EvalResidual(caseType, usable, K1, D1, K2, D2, x1, r1, out dummy3);
                double cost1 = 0;
                for (int i = 0; i < m; i++) cost1 += r1[i] * r1[i];
                cost1 *= 0.5;

                if (cost1 < cost)
                {
                    double rel = (cost - cost1) / cost;
                    x = x1;
                    r = r1;
                    cost = cost1;
                    lambda *= 0.3;
                    if (rel < 1e-12)
                    {
                        break;
                    }
                }
                else
                {
                    lambda *= 3.0;
                    if (lambda > 1e8 || cost < 1e-19) break;
                }
            }

            // ---- 校验并写回结果;失败时 res 保持进入函数前的闭式解 ----
            double postRms;
            int postInvalidCount;
            EvalResidual(caseType, usable, K1, D1, K2, D2, x, r, out postRms, out postInvalidCount);
            if (!ok || postInvalidCount > 0 || double.IsNaN(postRms) || double.IsInfinity(postRms)
                || postRms > preRms + 1e-9)
            {
                report = string.Format(
                    "精化结果无效(重投影RMS {0:0.000000}px → {1:0.000000}px, 深度无效角点 {2} 个),已保留闭式解",
                    preRms, postRms, postInvalidCount);
                return false;
            }

            double[] xfr = { x[0], x[1], x[2] };
            RodriguesToR(xfr, res.R);
            res.T[0] = x[3]; res.T[1] = x[4]; res.T[2] = x[5];
            ComputeResidual(caseType, records, res);
            res.ReprojectionRmsPx = postRms;
            res.PixelParameters = x;
            report = string.Format("重投影RMS {0:0.000000}px → {1:0.000000}px,迭代 {2} 次{3}",
                preRms, postRms, iters, ok ? "" : "(早停,结果可能未收敛)");
            return true;
        }

        #endregion

        #region 存取 YAML

        // ch: 保存/加载手眼结果(handeye.yml,按 caseType 分节)
        public static void Save(string path, HandEyeResult res)
        {
            SaveAll(path, res);
        }

        // ch: 一次性重写整个 handeye.yml(Write 模式,单文档扁平键),
        //     避免 Append 模式累积多文档导致文件损坏
        private static void WriteYaml(string path, Action<FileStorage> write)
        {
            string temp = path + "." + Guid.NewGuid().ToString("N") + ".yml";
            try
            {
                using (var fs = new FileStorage(temp, FileStorage.Modes.Write))
                {
                    if (!fs.IsOpened()) throw new System.IO.IOException("无法写入 " + path);
                    write(fs);
                }
                if (System.IO.File.Exists(path)) System.IO.File.Replace(temp, path, path + ".bak");
                else System.IO.File.Move(temp, path);
            }
            finally { if (System.IO.File.Exists(temp)) System.IO.File.Delete(temp); }
        }

        public static void SaveAll(string path, params HandEyeResult[] results)
        {
            WriteYaml(path, delegate(FileStorage fs)
            {
                foreach (HandEyeResult res in results)
                {
                    if (res == null || !res.Valid)
                    {
                        continue;
                    }
                    using (var mat = DoubleToMat(res.R)) fs.Write(res.CaseType + "_R", mat);
                    using (var mat = VecToMat(res.T)) fs.Write(res.CaseType + "_T", mat);
                    string p = res.CaseType + "_";
                    fs.Write(p + "residual", res.ResidualMm);
                    fs.Write(p + "camera", res.Camera);
                    fs.Write(p + "angle", res.MaxAngleDeg);
                    fs.Write(p + "pixel", res.ReprojectionRmsPx);
                    fs.Write(p + "grid", res.GridRms);
                    fs.Write(p + "holdout", res.HoldoutRms);
                    fs.Write(p + "frame", res.Frame);
                    fs.Write(p + "serial", res.Serial);
                    fs.Write(p + "source", res.Source);
                }
            });
        }

        private static double Metric(FileStorage fs, string key)
        {
            return fs[key].IsNone ? -1 : fs[key].ReadDouble();
        }

        private static string Field(FileStorage fs, string key)
        {
            return fs[key].IsNone ? "" : fs[key].ReadString();
        }

        public static HandEyeResult Load(string path, string caseType)
        {
            if (!System.IO.File.Exists(path))
            {
                return null;
            }
            try
            {
                HandEyeResult res = new HandEyeResult();
                res.CaseType = caseType;
                using (FileStorage fs = new FileStorage(path, FileStorage.Modes.Read))
                {
                    FileNode nr = fs[caseType + "_R"];
                    FileNode nt = fs[caseType + "_T"];
                    if (nr.IsNone || nt.IsNone)
                    {
                        return null;
                    }
                    Mat mR = nr.ReadMat();
                    Mat mT = nt.ReadMat();
                    res.R = MatToDouble2D(mR);
                    res.T = MatToDouble1D(mT);
                    string p = caseType + "_";
                    res.Camera = fs[p+"camera"].IsNone ? -1 : fs[p+"camera"].ReadInt();
                    res.ResidualMm = Metric(fs,p+"residual");
                    res.MaxAngleDeg = Metric(fs,p+"angle");
                    res.ReprojectionRmsPx = Metric(fs,p+"pixel");
                    res.GridRms = Metric(fs,p+"grid");
                    res.HoldoutRms = Metric(fs,p+"holdout");
                    res.Frame = Field(fs,p+"frame");
                    res.Serial = Field(fs,p+"serial");
                    res.Source = Field(fs,p+"source");
                    mR.Dispose(); mT.Dispose();
                }
                if (!IsRigid(res.R, res.T)) return null;
                res.Valid = true;
                return res;
            }
            catch (Exception)
            {
                return null;
            }
        }

        // ch: 保存全部手眼位姿记录(含角点/板参数/采集相机),文件: handeye_poses.yml
        public static void SaveRecords(string path, List<HandEyePoseRecord> records)
        {
            WriteYaml(path, delegate(FileStorage fs)
            {
                fs.Write("count", records.Count);
                for (int i = 0; i < records.Count; i++)
                {
                    HandEyePoseRecord rec = records[i];
                    string p = "pose" + i + "_";
                    fs.Write(p + "time", rec.Time.ToString("yyyy-MM-dd HH:mm:ss"));
                    fs.Write(p + "found", rec.BoardFound ? 1 : 0);
                    fs.Write(p + "cam", rec.CamIdx);
                    fs.Write(p + "image", rec.ImageFile);
                    fs.Write(p + "scene", rec.Scene);
                    fs.Write(p + "frame", rec.Frame);
                    fs.Write(p + "serial", rec.Serial);
                    fs.Write(p + "cols", rec.BoardCols);
                    fs.Write(p + "rows", rec.BoardRows);
                    fs.Write(p + "square", rec.SquareMm);
                    using (var mat = DoubleToMat(rec.Rfb)) fs.Write(p + "Rfb", mat);
                    using (var mat = VecToMat(rec.Tfb)) fs.Write(p + "Tfb", mat);
                    using (var mat = DoubleToMat(rec.Rbc)) fs.Write(p + "Rbc", mat);
                    using (var mat = VecToMat(rec.Tbc)) fs.Write(p + "Tbc", mat);
                    if (rec.Corners != null && rec.Corners.Length > 0)
                    {
                        Mat cm = new Mat(rec.Corners.Length, 2, MatType.CV_64FC1);
                        for (int k = 0; k < rec.Corners.Length; k++)
                        {
                            cm.Set<double>(k, 0, rec.Corners[k].X);
                            cm.Set<double>(k, 1, rec.Corners[k].Y);
                        }
                        fs.Write(p + "corners", cm);
                        cm.Dispose();
                    }
                }
            });
        }

        // ch: 加载手眼位姿记录;文件不存在或损坏时返回 null
        public static List<HandEyePoseRecord> LoadRecords(string path)
        {
            if (!System.IO.File.Exists(path))
            {
                return null;
            }
            try
            {
                List<HandEyePoseRecord> records = new List<HandEyePoseRecord>();
                using (FileStorage fs = new FileStorage(path, FileStorage.Modes.Read))
                {
                    FileNode nCount = fs["count"];
                    if (nCount.IsNone)
                    {
                        return null;
                    }
                    int count = nCount.ReadInt();
                    if (count < 0) return null;
                    for (int i = 0; i < count; i++)
                    {
                        string p = "pose" + i + "_";
                        FileNode nRfb = fs[p + "Rfb"];
                        if (nRfb.IsNone)
                        {
                            return null;
                        }
                        HandEyePoseRecord rec = new HandEyePoseRecord();
                        using (var m = nRfb.ReadMat()) rec.Rfb = MatToDouble2D(m);
                        using (var m = fs[p + "Tfb"].ReadMat()) rec.Tfb = MatToDouble1D(m);
                        using (var m = fs[p + "Rbc"].ReadMat()) rec.Rbc = MatToDouble2D(m);
                        using (var m = fs[p + "Tbc"].ReadMat()) rec.Tbc = MatToDouble1D(m);
                        FileNode nFound = fs[p + "found"];
                        rec.BoardFound = nFound.IsNone || nFound.ReadInt() != 0;
                        rec.ImageFile = Field(fs,p+"image");
                        rec.Scene = Field(fs,p+"scene");
                        rec.Frame = Field(fs,p+"frame");
                        rec.Serial = Field(fs,p+"serial");
                        FileNode nCam = fs[p + "cam"];
                        rec.CamIdx = nCam.IsNone ? 0 : nCam.ReadInt();
                        FileNode nCols = fs[p + "cols"];
                        rec.BoardCols = nCols.IsNone ? 0 : nCols.ReadInt();
                        FileNode nRows = fs[p + "rows"];
                        rec.BoardRows = nRows.IsNone ? 0 : nRows.ReadInt();
                        FileNode nSq = fs[p + "square"];
                        rec.SquareMm = nSq.IsNone ? 0 : nSq.ReadDouble();
                        FileNode nTime = fs[p + "time"];
                        rec.Time = DateTime.Now;
                        if (!nTime.IsNone)
                        {
                            DateTime t;
                            if (DateTime.TryParse(nTime.ReadString(), out t))
                            {
                                rec.Time = t;
                            }
                        }
                        FileNode nCor = fs[p + "corners"];
                        if (!nCor.IsNone)
                        {
                            Mat cm = nCor.ReadMat();
                            if (cm != null && !cm.Empty())
                            {
                                if (cm.Cols != 2 || cm.Type() != MatType.CV_64FC1) { cm.Dispose(); return null; }
                                rec.Corners = new Point2f[cm.Rows];
                                for (int k = 0; k < cm.Rows; k++)
                                {
                                    rec.Corners[k] = new Point2f((float)cm.Get<double>(k, 0), (float)cm.Get<double>(k, 1));
                                }
                            }
                            if (cm != null)
                            {
                                cm.Dispose();
                            }
                        }
                        if (rec.Tfb.Length != 3 || rec.Tbc.Length != 3 ||
                            (rec.CamIdx != 0 && rec.CamIdx != 1)) return null;
                        records.Add(rec);
                    }
                }
                return records;
            }
            catch (Exception)
            {
                return null;
            }
        }

        #endregion

        #region 自检:合成数据验证两种情形求解正确性

        // ch: 合成随机刚体位姿
        private static void RandomPose(Random rnd, double rotDegMax, double transMax, double[,] R, double[] t)
        {
            EulerToR(
                (rnd.NextDouble() * 2 - 1) * rotDegMax,
                (rnd.NextDouble() * 2 - 1) * rotDegMax,
                (rnd.NextDouble() * 2 - 1) * rotDegMax, R);
            t[0] = (rnd.NextDouble() * 2 - 1) * transMax;
            t[1] = (rnd.NextDouble() * 2 - 1) * transMax;
            t[2] = (rnd.NextDouble() * 2 - 1) * transMax;
        }

        /// <summary>
        /// 自检:分别合成两种情形的手眼数据,求解并与真值对比。
        /// 返回多行文本报告;任何一项误差超限返回 false。
        /// </summary>
        public static bool RunSelfTest(out string report)
        {
            System.Text.StringBuilder sb = new System.Text.StringBuilder();
            Random rnd = new Random(20261019);
            bool allOk = true;

            // ---- 情形1: 眼在手 ----
            {
                double[,] XgtR = new double[3, 3];
                double[] XgtT = new double[3];
                RandomPose(rnd, 30, 100, XgtR, XgtT);                    // X = T_cam→flange 真值
                double[,] WR = new double[3, 3];
                double[] WT = new double[3];
                RandomPose(rnd, 40, 300, WR, WT);                        // W = 板在基座系(固定)

                List<HandEyePoseRecord> recs = new List<HandEyePoseRecord>();
                for (int i = 0; i < 10; i++)
                {
                    double[,] AR = new double[3, 3];
                    double[] AT = new double[3];
                    RandomPose(rnd, 25, 400, AR, AT);                    // A_i = T_flange→base
                    double[,] XiR = new double[3, 3];
                    double[] XiT = new double[3];
                    RigidInvert(XgtR, XgtT, XiR, XiT);
                    double[,] AiR = new double[3, 3];
                    double[] AiT = new double[3];
                    RigidInvert(AR, AT, AiR, AiT);
                    // C_i = X⁻¹·A⁻¹·W(由 W = A·X·C)
                    double[,] t1R = new double[3, 3];
                    double[] t1T = new double[3];
                    Compose(XiR, XiT, AiR, AiT, t1R, t1T);
                    double[,] CR = new double[3, 3];
                    double[] CT = new double[3];
                    Compose(t1R, t1T, WR, WT, CR, CT);

                    HandEyePoseRecord rec = new HandEyePoseRecord();
                    rec.Rfb = AR; rec.Tfb = AT;
                    rec.Rbc = CR; rec.Tbc = CT;
                    recs.Add(rec);
                }
                HandEyeResult res = Solve(CaseEyeInHand, recs);
                double[,] dR = new double[3, 3];
                double[,] XgiR = new double[3, 3];
                double[] dummy0 = new double[3];
                RigidInvert(XgtR, XgtT, XgiR, dummy0);
                MulMat3(res.R, XgiR, dR);
                double angErr = RotationAngleDeg(dR);
                double tErr = Math.Sqrt(
                    Math.Pow(res.T[0] - XgtT[0], 2) +
                    Math.Pow(res.T[1] - XgtT[1], 2) +
                    Math.Pow(res.T[2] - XgtT[2], 2));
                sb.AppendLine(string.Format("[眼在手自检] 旋转误差={0:0.000000}deg, 平移误差={1:0.000000}mm, 残差σ={2:0.000000}mm",
                    angErr, tErr, res.ResidualMm));
                if (!res.Valid || angErr > 0.0001 || tErr > TargetMm)
                {
                    allOk = false;
                }
            }

            // ---- 情形2: 眼在手外 ----
            {
                double[,] XgtR = new double[3, 3];
                double[] XgtT = new double[3];
                RandomPose(rnd, 30, 300, XgtR, XgtT);                    // X = T_cam→base 真值
                double[,] YR = new double[3, 3];
                double[] YT = new double[3];
                RandomPose(rnd, 40, 100, YR, YT);                        // Y = 板在法兰系(固定)

                List<HandEyePoseRecord> recs = new List<HandEyePoseRecord>();
                for (int i = 0; i < 10; i++)
                {
                    double[,] AR = new double[3, 3];
                    double[] AT = new double[3];
                    RandomPose(rnd, 25, 400, AR, AT);                    // A_i = T_flange→base
                    double[,] XiR = new double[3, 3];
                    double[] XiT = new double[3];
                    RigidInvert(XgtR, XgtT, XiR, XiT);
                    // C_i = X⁻¹·A·Y(由 X·C = A·Y)
                    double[,] t1R = new double[3, 3];
                    double[] t1T = new double[3];
                    Compose(XiR, XiT, AR, AT, t1R, t1T);
                    double[,] CR = new double[3, 3];
                    double[] CT = new double[3];
                    Compose(t1R, t1T, YR, YT, CR, CT);

                    HandEyePoseRecord rec = new HandEyePoseRecord();
                    rec.Rfb = AR; rec.Tfb = AT;
                    rec.Rbc = CR; rec.Tbc = CT;
                    recs.Add(rec);
                }
                HandEyeResult res = Solve(CaseEyeToHand, recs);
                double[,] dR = new double[3, 3];
                double[,] XgiR = new double[3, 3];
                double[] dummy0 = new double[3];
                RigidInvert(XgtR, XgtT, XgiR, dummy0);
                MulMat3(res.R, XgiR, dR);
                double angErr = RotationAngleDeg(dR);
                double tErr = Math.Sqrt(
                    Math.Pow(res.T[0] - XgtT[0], 2) +
                    Math.Pow(res.T[1] - XgtT[1], 2) +
                    Math.Pow(res.T[2] - XgtT[2], 2));
                sb.AppendLine(string.Format("[眼在手外自检] 旋转误差={0:0.000000}deg, 平移误差={1:0.000000}mm, 残差σ={2:0.000000}mm",
                    angErr, tErr, res.ResidualMm));
                if (!res.Valid || angErr > 0.0001 || tErr > TargetMm)
                {
                    allOk = false;
                }
            }

            // ---- 情形3: 联合非线性精化(带角点噪声,验证 LM 收敛) ----
            {
                Mat K = new Mat(3, 3, MatType.CV_64FC1, new Scalar(0));
                K.Set<double>(0, 0, 3000); K.Set<double>(0, 2, 1536);
                K.Set<double>(1, 1, 3000); K.Set<double>(1, 2, 1024); K.Set<double>(2, 2, 1);
                Mat D = new Mat(1, 5, MatType.CV_64FC1, new Scalar(0));
                double[,] XgtR = new double[3, 3];
                double[] XgtT = new double[3];
                RandomPose(rnd, 20, 80, XgtR, XgtT);                          // X 真值
                double[,] WR = new double[3, 3];
                double[] WT = new double[3];
                RandomPose(rnd, 30, 150, WR, WT);
                WT[2] += 500;                                                // 板在相机前方 ~500mm(真实采集几何)
                int bCols = 8, bRows = 11;
                float bSq = 20f;
                List<HandEyePoseRecord> recs = new List<HandEyePoseRecord>();
                for (int i = 0; i < 8; i++)
                {
                    double[,] AR = new double[3, 3];
                    double[] AT = new double[3];
                    RandomPose(rnd, 15, 120, AR, AT);                        // 位姿变化幅度贴近实际
                    double[,] XiR = new double[3, 3];
                    double[] XiT = new double[3];
                    RigidInvert(XgtR, XgtT, XiR, XiT);
                    double[,] AiR = new double[3, 3];
                    double[] AiT = new double[3];
                    RigidInvert(AR, AT, AiR, AiT);
                    double[,] t1R = new double[3, 3];
                    double[] t1T = new double[3];
                    Compose(XiR, XiT, AiR, AiT, t1R, t1T);
                    double[,] CR = new double[3, 3];
                    double[] CT = new double[3];
                    Compose(t1R, t1T, WR, WT, CR, CT);

                    Point2f[] corners = new Point2f[bCols * bRows];
                    for (int k = 0; k < corners.Length; k++)
                    {
                        int row = k / bCols, col = k % bCols;
                        double[] pb = { col * bSq, row * bSq, 0 };
                        double[] pc = new double[3];
                        TransformPoint(CR, CT, pb, pc);
                        double u, v;
                        ProjectPoint(K, D, pc, out u, out v);
                        corners[k] = new Point2f(
                            (float)(u + (rnd.NextDouble() - 0.5) * 0.2),
                            (float)(v + (rnd.NextDouble() - 0.5) * 0.2));      // ±0.1px 噪声
                    }

                    HandEyePoseRecord rec = new HandEyePoseRecord();
                    rec.Rfb = AR; rec.Tfb = AT;
                    rec.Rbc = CR; rec.Tbc = CT;
                    rec.Corners = corners;
                    rec.BoardCols = bCols; rec.BoardRows = bRows; rec.SquareMm = bSq;
                    rec.CamIdx = 0;
                    recs.Add(rec);
                }
                HandEyeResult res = Solve(CaseEyeInHand, recs);
                // 扰动 X(+3mm / +1deg)作为精化初值
                double[,] pertR = new double[3, 3];
                EulerToR(1.0, -0.7, 0.8, pertR);
                double[,] newR = new double[3, 3];
                MulMat3(pertR, res.R, newR);
                res.R = newR;
                res.T[0] += 3; res.T[1] -= 2; res.T[2] += 4;
                string jrReport;
                bool jrOk = JointRefine(CaseEyeInHand, recs, K, D, null, null, res, out jrReport);
                double[,] dR3 = new double[3, 3];
                double[,] XgiR3 = new double[3, 3];
                double[] dummy3 = new double[3];
                RigidInvert(XgtR, XgtT, XgiR3, dummy3);
                MulMat3(res.R, XgiR3, dR3);
                double angErr3 = RotationAngleDeg(dR3);
                double tErr3 = Math.Sqrt(
                    Math.Pow(res.T[0] - XgtT[0], 2) +
                    Math.Pow(res.T[1] - XgtT[1], 2) +
                    Math.Pow(res.T[2] - XgtT[2], 2));
                sb.AppendLine(string.Format("[联合精化自检] {0};旋转误差={1:0.000000}deg, 平移误差={2:0.000000}mm",
                    jrOk ? jrReport : "未运行: " + jrReport, angErr3, tErr3));
                if (!jrOk || angErr3 > 0.01 || tErr3 > 0.02)
                {
                    allOk = false;
                }

                // ---- 情形4: 全部算法分别精化,验证多初值最优选择 ----
                int bestMethod;
                string bestReport;
                HandEyeResult best = SolveBest(CaseEyeInHand, recs, K, D, null, null,
                    true, out bestMethod, out bestReport);
                double[,] dR4 = new double[3, 3];
                MulMat3(best.R, XgiR3, dR4);
                double angErr4 = RotationAngleDeg(dR4);
                double tErr4 = Math.Sqrt(
                    Math.Pow(best.T[0] - XgtT[0], 2) +
                    Math.Pow(best.T[1] - XgtT[1], 2) +
                    Math.Pow(best.T[2] - XgtT[2], 2));
                sb.AppendLine(bestReport.TrimEnd());
                sb.AppendLine(string.Format(
                    "[多初值精化自检] 最优初值={0}, 重投影RMS={1:0.000000}px, 旋转误差={2:0.000000}deg, 平移误差={3:0.000000}mm",
                    MethodDisplayName(bestMethod), best.ReprojectionRmsPx, angErr4, tErr4));
                if (!best.Valid || bestMethod < MethodTsai || bestMethod > MethodDaniilidis
                    || best.ReprojectionRmsPx < 0 || angErr4 > 0.01 || tErr4 > 0.02)
                {
                    allOk = false;
                }

                // ---- 情形5: 眼在手外联合精化,覆盖 P_cam=X⁻¹·A·Y·P_b 运动链 ----
                List<HandEyePoseRecord> recsToHand = new List<HandEyePoseRecord>();
                bool geometryOk = true;
                for (int i = 0; i < recs.Count; i++)
                {
                    double[,] AR = recs[i].Rfb;
                    double[] AT = recs[i].Tfb;
                    double[,] XiR = new double[3, 3];
                    double[] XiT = new double[3];
                    RigidInvert(XgtR, XgtT, XiR, XiT);
                    double[,] t1R = new double[3, 3];
                    double[] t1T = new double[3];
                    Compose(XiR, XiT, AR, AT, t1R, t1T);
                    double[,] CR = new double[3, 3];
                    double[] CT = new double[3];
                    Compose(t1R, t1T, WR, WT, CR, CT);             // C=X⁻¹·A·Y

                    Point2f[] corners = new Point2f[bCols * bRows];
                    for (int k = 0; k < corners.Length; k++)
                    {
                        int row = k / bCols, col = k % bCols;
                        double[] pb = { col * bSq, row * bSq, 0 };
                        double[] pc = new double[3];
                        TransformPoint(CR, CT, pb, pc);
                        double u, v;
                        if (!ProjectPoint(K, D, pc, out u, out v)) geometryOk = false;
                        corners[k] = new Point2f((float)u, (float)v);
                    }
                    HandEyePoseRecord rec = new HandEyePoseRecord();
                    rec.Rfb = AR; rec.Tfb = AT; rec.Rbc = CR; rec.Tbc = CT;
                    rec.Corners = corners; rec.BoardCols = bCols; rec.BoardRows = bRows;
                    rec.SquareMm = bSq; rec.CamIdx = 0;
                    recsToHand.Add(rec);
                }
                HandEyeResult rt = Solve(CaseEyeToHand, recsToHand, MethodPark);
                double[,] rtPertR = new double[3, 3];
                MulMat3(pertR, rt.R, rtPertR);
                rt.R = rtPertR;
                rt.T[0] += 3; rt.T[1] -= 2; rt.T[2] += 4;
                string rtReport;
                bool rtOk = JointRefine(CaseEyeToHand, recsToHand, K, D, null, null, rt, out rtReport);
                double[,] dR5 = new double[3, 3];
                MulMat3(rt.R, XgiR3, dR5);
                double angErr5 = RotationAngleDeg(dR5);
                double tErr5 = Math.Sqrt(
                    Math.Pow(rt.T[0] - XgtT[0], 2) +
                    Math.Pow(rt.T[1] - XgtT[1], 2) +
                    Math.Pow(rt.T[2] - XgtT[2], 2));
                sb.AppendLine(string.Format("[眼在手外精化自检] {0};旋转误差={1:0.000000}deg, 平移误差={2:0.000000}mm",
                    rtOk ? rtReport : "未运行: " + rtReport, angErr5, tErr5));
                if (!geometryOk || !rtOk || angErr5 > 0.0001 || tErr5 > TargetMm)
                {
                    allOk = false;
                }
                // 以未扰动的原始板位姿为真值，验证 3D 优化与逐一留出。
                foreach (var scene in new[] { CaseEyeInHand, CaseEyeToHand })
                {
                    var records = scene == CaseEyeInHand ? recs : recsToHand;
                    var eval = Evaluate(scene, records, null, null, MethodAuto, Objective.Space, true, null);
                    double err = 0;
                    for (int i = 0; i < 3; i++) err += Math.Pow(eval.Result.T[i]-XgtT[i],2);
                    sb.AppendLine(string.Format("[{0} 无噪声板位姿] 平移误差={1:E4} mm, 整板留一={2:E4} mm",
                        scene, Math.Sqrt(err), eval.Result.HoldoutRms));
                    allOk &= Math.Sqrt(err) <= TargetMm && eval.Holdout.Count == records.Count &&
                        eval.Result.HoldoutRms >= 0 && eval.Result.HoldoutRms <= TargetMm;
                }
                var fit = Evaluate(CaseEyeToHand, recsToHand, K, D, MethodPark, Objective.Pixels, true, null);
                double positionError = 0;
                for (int i = 0; i < 3; i++) positionError += Math.Pow(fit.Result.T[i]-XgtT[i],2);
                sb.AppendLine(string.Format("[无噪声投影角点 → PnP → 联合精化] 平移误差={0:E4} mm",Math.Sqrt(positionError)));
                allOk &= fit.Holdout.Count == recsToHand.Count && Math.Sqrt(positionError) <= TargetMm;
                var bad = recs.ConvertAll(p => p.Copy());
                bad[1].CamIdx = 1;
                allOk &= !Solve(CaseEyeInHand,bad).Valid;
                bad[1].CamIdx = 0;
                bad[0].Frame = "E0"; bad[1].Frame = "E1";
                allOk &= !Solve(CaseEyeInHand,bad).Valid;
                bad[1].Frame = "E0";
                for (int i = 0; i < bad.Count; i++)
                {
                    bad[i].Rfb = new double[3,3];
                    EulerToR(0,0,i*8,bad[i].Rfb);
                }
                allOk &= !Solve(CaseEyeInHand,bad).Valid;
                var singular = new double[3,3]; var again = new double[3,3]; var vector = new double[3];
                EulerToR(180,0,0,singular);
                RToRodrigues(singular,vector); RodriguesToR(vector,again);
                allOk &= Math.Abs(again[2,2]+1) < 1e-12;
                sb.AppendLine("以上为合成测试，不能代替设备精度验收。");
                K.Dispose();
                D.Dispose();
            }

            sb.AppendLine(allOk ? "自检通过:闭式求解、联合精化与多初值选择均正常" : "自检失败:存在超差项");
            report = sb.ToString();
            return allOk;
        }

        #endregion
    }
}
