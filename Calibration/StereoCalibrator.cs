using System;
using System.Collections.Generic;
using OpenCvSharp;

namespace CupDimpleStereo
{
    /// <summary>
    /// 双目标定结果:内参、畸变、外参、Q 矩阵、校正映射。
    /// </summary>
    public class StereoCalibData
    {
        public bool Loaded = false;
        public Size ImageSize = new Size(0, 0);
        public Mat K1, D1, K2, D2;              // 左右内参/畸变
        public Mat R, T;                        // 双相机外参(右相对左)
        public Mat Q;                           // 视差→三维坐标矩阵
        public Mat MapL1, MapL2, MapR1, MapR2;  // 立体校正映射

        public bool IsReady
        {
            get { return Loaded && Q != null && !Q.Empty() && MapL1 != null; }
        }

        public void Dispose()
        {
            DisposeMat(ref K1);
            DisposeMat(ref D1);
            DisposeMat(ref K2);
            DisposeMat(ref D2);
            DisposeMat(ref R);
            DisposeMat(ref T);
            DisposeMat(ref Q);
            DisposeMat(ref MapL1);
            DisposeMat(ref MapL2);
            DisposeMat(ref MapR1);
            DisposeMat(ref MapR2);
            Loaded = false;
        }

        private static void DisposeMat(ref Mat m)
        {
            if (m != null)
            {
                m.Dispose();
                m = null;
            }
        }
    }

    /// <summary>
    /// 相机标定(单目 + 双目)与立体校正,OpenCvSharp 封装。
    /// 标定结果用 FileStorage(YAML) 存取。
    /// </summary>
    public static class StereoCalibrator
    {
        // ch: 找棋盘格角点(内角点 cols x rows)
        public static bool FindBoard(Mat gray, int cols, int rows, out Point2f[] corners)
        {
            corners = null;
            Point2f[] found;
            bool ok = Cv2.FindChessboardCornersSB(gray, new Size(cols, rows), out found, ChessboardFlags.NormalizeImage);
            if (!ok || found == null || found.Length != cols * rows)
            {
                return false;
            }
            corners = found;
            return true;
        }

        // ch: 生成标定板三维点集 z=0 平面,网格间距 squareMm
        private static Mat BuildObjectPoints(int cols, int rows, float squareMm)
        {
            int n = cols * rows;
            Mat obj = new Mat(n, 3, MatType.CV_32FC1);
            for (int i = 0; i < rows; i++)
            {
                for (int j = 0; j < cols; j++)
                {
                    int idx = i * cols + j;
                    obj.Set<float>(idx, 0, j * squareMm);
                    obj.Set<float>(idx, 1, i * squareMm);
                    obj.Set<float>(idx, 2, 0f);
                }
            }
            return obj;
        }

        // ch: 角点数组 → (N,2) Mat
        private static Mat CornersToMat(Point2f[] corners)
        {
            Mat m = new Mat(corners.Length, 2, MatType.CV_32FC1);
            for (int i = 0; i < corners.Length; i++)
            {
                m.Set<float>(i, 0, corners[i].X);
                m.Set<float>(i, 1, corners[i].Y);
            }
            return m;
        }

        // ch: 从一批灰度图提取角点;找不到角的图跳过,坏图下标写入 badIdx(可为 null)
        private static bool ExtractPoints(List<Mat> grayImages, int cols, int rows, float squareMm,
            out List<Mat> objPoints, out List<Mat> imgPoints, List<int> badIdx)
        {
            objPoints = new List<Mat>();
            imgPoints = new List<Mat>();
            for (int i = 0; i < grayImages.Count; i++)
            {
                Point2f[] corners;
                if (!FindBoard(grayImages[i], cols, rows, out corners))
                {
                    if (badIdx != null) badIdx.Add(i);
                    continue;
                }
                objPoints.Add(BuildObjectPoints(cols, rows, squareMm));
                imgPoints.Add(CornersToMat(corners));
            }
            return objPoints.Count > 0;
        }

        private static void ReleasePointLists(List<Mat> objPoints, List<Mat> imgPoints)
        {
            foreach (Mat m in objPoints) m.Dispose();
            foreach (Mat m in imgPoints) m.Dispose();
            objPoints.Clear();
            imgPoints.Clear();
        }

        // ch: 单目标定,返回重投影 RMS(px);有效图 < minValid 时返回 -1
        public static double CalibrateMono(List<Mat> grayImages, Size imageSize, int cols, int rows, float squareMm,
            Mat K, Mat D, List<int> badIdx, int minValid)
        {
            List<Mat> objPoints, imgPoints;
            if (!ExtractPoints(grayImages, cols, rows, squareMm, out objPoints, out imgPoints, badIdx)
                || imgPoints.Count < minValid)
            {
                ReleasePointLists(objPoints, imgPoints);
                return -1;
            }
            Mat[] rvecs, tvecs;
            double rms = Cv2.CalibrateCamera(objPoints, imgPoints, imageSize, K, D, out rvecs, out tvecs,
                CalibrationFlags.None,
                new TermCriteria?(new TermCriteria(CriteriaTypes.Eps | CriteriaTypes.MaxIter, 100, 1e-8)));
            ReleasePointLists(objPoints, imgPoints);
            return rms;
        }

        // ch: 双目标定(先单目标定左右,再 FixIntrinsic 求外参),返回双目 RMS;
        //     某一对只要有一侧找不到角点就整对跳过,坏对下标写入 badPairIdx(可为 null);
        //     有效对 < minValid 时返回 -2
        // en: Stereo calibration. Calibrate each camera first, then find R/T with FixIntrinsic.
        public static double CalibrateStereo(List<Mat> grayL, List<Mat> grayR, Size imageSize,
            int cols, int rows, float squareMm,
            Mat K1, Mat D1, Mat K2, Mat D2, Mat R, Mat T,
            List<int> badPairIdx, int minValid)
        {
            if (grayL.Count != grayR.Count || grayL.Count == 0)
            {
                return -1;
            }
            List<Mat> objL = new List<Mat>(), imgL = new List<Mat>();
            List<Mat> objR = new List<Mat>(), imgR = new List<Mat>();
            for (int i = 0; i < grayL.Count; i++)
            {
                Point2f[] cL, cR;
                bool okL = FindBoard(grayL[i], cols, rows, out cL);
                bool okR = FindBoard(grayR[i], cols, rows, out cR);
                if (!okL || !okR)
                {
                    if (badPairIdx != null) badPairIdx.Add(i);
                    continue;
                }
                objL.Add(BuildObjectPoints(cols, rows, squareMm)); imgL.Add(CornersToMat(cL));
                objR.Add(BuildObjectPoints(cols, rows, squareMm)); imgR.Add(CornersToMat(cR));
            }
            if (objL.Count < minValid)
            {
                ReleasePointLists(objL, imgL);
                ReleasePointLists(objR, imgR);
                return -2;
            }

            // 先各自单目标定
            Mat[] rvecs, tvecs;
            Cv2.CalibrateCamera(objL, imgL, imageSize, K1, D1, out rvecs, out tvecs,
                CalibrationFlags.None,
                new TermCriteria?(new TermCriteria(CriteriaTypes.Eps | CriteriaTypes.MaxIter, 100, 1e-8)));
            Cv2.CalibrateCamera(objR, imgR, imageSize, K2, D2, out rvecs, out tvecs,
                CalibrationFlags.None,
                new TermCriteria?(new TermCriteria(CriteriaTypes.Eps | CriteriaTypes.MaxIter, 100, 1e-8)));

            // 双目标定(固定内参)
            Mat E = new Mat();
            Mat F = new Mat();
            double rms = Cv2.StereoCalibrate(objL, imgL, imgR, K1, D1, K2, D2, imageSize, R, T, E, F,
                CalibrationFlags.FixIntrinsic,
                new TermCriteria?(new TermCriteria(CriteriaTypes.Eps | CriteriaTypes.MaxIter, 100, 1e-8)));
            E.Dispose();
            F.Dispose();
            ReleasePointLists(objL, imgL);
            ReleasePointLists(objR, imgR);
            return rms;
        }

        // ch: 立体校正:生成左右校正映射 + Q 矩阵
        public static bool BuildRectifyMaps(StereoCalibData data)
        {
            OutputArray oR1 = OutputArray.Create(new Mat());
            OutputArray oR2 = OutputArray.Create(new Mat());
            OutputArray oP1 = OutputArray.Create(new Mat());
            OutputArray oP2 = OutputArray.Create(new Mat());
            OutputArray oQ = OutputArray.Create(new Mat());
            Cv2.StereoRectify(data.K1, data.D1, data.K2, data.D2, data.ImageSize,
                data.R, data.T, oR1, oR2, oP1, oP2, oQ,
                StereoRectificationFlags.ZeroDisparity, -1.0, new Size?());
            Mat R1 = oR1.GetMat();
            Mat R2 = oR2.GetMat();
            Mat P1 = oP1.GetMat();
            Mat P2 = oP2.GetMat();
            data.Q = oQ.GetMat();

            OutputArray oMl1 = OutputArray.Create(new Mat());
            OutputArray oMl2 = OutputArray.Create(new Mat());
            Cv2.InitUndistortRectifyMap(data.K1, data.D1, R1, P1, data.ImageSize, MatType.CV_16SC2, oMl1, oMl2);
            data.MapL1 = oMl1.GetMat();
            data.MapL2 = oMl2.GetMat();

            OutputArray oMr1 = OutputArray.Create(new Mat());
            OutputArray oMr2 = OutputArray.Create(new Mat());
            Cv2.InitUndistortRectifyMap(data.K2, data.D2, R2, P2, data.ImageSize, MatType.CV_16SC2, oMr1, oMr2);
            data.MapR1 = oMr1.GetMat();
            data.MapR2 = oMr2.GetMat();
            return data.Q != null && !data.Q.Empty();
        }

        // ch: 校正一幅图(左/右),返回新 Mat(调用方负责释放)
        public static Mat Rectify(Mat src, bool isLeft, StereoCalibData data)
        {
            if (data == null || !data.IsReady)
            {
                return null;
            }
            Mat dst = new Mat();
            if (isLeft)
            {
                Cv2.Remap(src, dst, data.MapL1, data.MapL2, InterpolationFlags.Linear);
            }
            else
            {
                Cv2.Remap(src, dst, data.MapR1, data.MapR2, InterpolationFlags.Linear);
            }
            return dst;
        }

        // ch: 保存标定结果到 YAML 文件
        public static void Save(StereoCalibData data, string path)
        {
            using (FileStorage fs = new FileStorage(path, FileStorage.Modes.Write))
            {
                fs.Write("imageWidth", data.ImageSize.Width);
                fs.Write("imageHeight", data.ImageSize.Height);
                fs.Write("K1", data.K1);
                fs.Write("D1", data.D1);
                fs.Write("K2", data.K2);
                fs.Write("D2", data.D2);
                fs.Write("R", data.R);
                fs.Write("T", data.T);
                fs.Write("Q", data.Q);
            }
        }

        // ch: 从 YAML 加载标定结果,并重建校正映射
        public static StereoCalibData Load(string path)
        {
            if (!System.IO.File.Exists(path))
            {
                return null;
            }
            StereoCalibData data = new StereoCalibData();
            using (FileStorage fs = new FileStorage(path, FileStorage.Modes.Read))
            {
                data.ImageSize = new Size(fs["imageWidth"].ReadInt(), fs["imageHeight"].ReadInt());
                data.K1 = fs["K1"].ReadMat();
                data.D1 = fs["D1"].ReadMat();
                data.K2 = fs["K2"].ReadMat();
                data.D2 = fs["D2"].ReadMat();
                data.R = fs["R"].ReadMat();
                data.T = fs["T"].ReadMat();
                data.Q = fs["Q"].ReadMat();
            }
            if (data.K1 == null || data.K1.Empty() || data.Q == null || data.Q.Empty())
            {
                data.Dispose();
                return null;
            }
            if (!BuildRectifyMaps(data))
            {
                data.Dispose();
                return null;
            }
            data.Loaded = true;
            return data;
        }

        // ch: 只保存单目内参(标了哪个存哪个,未标的字段不写),供手眼标定单独使用
        public static void SaveMono(StereoCalibData data, string path)
        {
            using (FileStorage fs = new FileStorage(path, FileStorage.Modes.Write))
            {
                fs.Write("imageWidth", data.ImageSize.Width);
                fs.Write("imageHeight", data.ImageSize.Height);
                if (data.K1 != null && !data.K1.Empty()) fs.Write("K1", data.K1);
                if (data.D1 != null && !data.D1.Empty()) fs.Write("D1", data.D1);
                if (data.K2 != null && !data.K2.Empty()) fs.Write("K2", data.K2);
                if (data.D2 != null && !data.D2.Empty()) fs.Write("D2", data.D2);
            }
        }

        // ch: 加载单目内参文件。只有内参、没有 Q/校正映射,Loaded=false、IsReady=false,
        //     可用于手眼标定，不能开启双目校正预览。
        public static StereoCalibData LoadMono(string path)
        {
            if (!System.IO.File.Exists(path))
            {
                return null;
            }
            StereoCalibData data = new StereoCalibData();
            using (FileStorage fs = new FileStorage(path, FileStorage.Modes.Read))
            {
                data.ImageSize = new Size(fs["imageWidth"].ReadInt(), fs["imageHeight"].ReadInt());
                if (!fs["K1"].IsNone) data.K1 = fs["K1"].ReadMat();
                if (!fs["D1"].IsNone) data.D1 = fs["D1"].ReadMat();
                if (!fs["K2"].IsNone) data.K2 = fs["K2"].ReadMat();
                if (!fs["D2"].IsNone) data.D2 = fs["D2"].ReadMat();
            }
            bool any = (data.K1 != null && !data.K1.Empty()) || (data.K2 != null && !data.K2.Empty());
            if (!any)
            {
                data.Dispose();
                return null;
            }
            return data;
        }

        // ch: 把 src 中非空的单目内参并入 dst(所有权转移,src 对应字段置空),
        //     不动 dst 已有的双目外参/Q/校正映射
        public static void MergeMono(StereoCalibData dst, StereoCalibData src)
        {
            if (src.K1 != null && !src.K1.Empty())
            {
                if (dst.K1 != null) dst.K1.Dispose();
                dst.K1 = src.K1; src.K1 = null;
            }
            if (src.D1 != null && !src.D1.Empty())
            {
                if (dst.D1 != null) dst.D1.Dispose();
                dst.D1 = src.D1; src.D1 = null;
            }
            if (src.K2 != null && !src.K2.Empty())
            {
                if (dst.K2 != null) dst.K2.Dispose();
                dst.K2 = src.K2; src.K2 = null;
            }
            if (src.D2 != null && !src.D2.Empty())
            {
                if (dst.D2 != null) dst.D2.Dispose();
                dst.D2 = src.D2; src.D2 = null;
            }
            if (src.ImageSize.Width > 0 && src.ImageSize.Height > 0)
            {
                dst.ImageSize = src.ImageSize;
            }
        }
    }
}
