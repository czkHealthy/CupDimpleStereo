using System;
using System.Drawing;
using System.IO;
using OpenCvSharp;

namespace CupDimpleStereo
{
    /// <summary>
    /// 相机预览图像转换与标定图灰度转换。
    /// </summary>
    public static class FrameConverter
    {
        // ch: Mat → Bitmap(经 BMP 编码,显示用)
        public static Bitmap ToBitmap(Mat mat)
        {
            if (mat == null || mat.Empty())
            {
                return null;
            }
            try
            {
                byte[] data = mat.ImEncode(".bmp");
                using (MemoryStream ms = new MemoryStream(data))
                {
                    return new Bitmap(ms);
                }
            }
            catch (Exception)
            {
                return null;
            }
        }

        // ch: 转灰度(已是灰度则直接返回原图引用)
        public static Mat ToGray(Mat src)
        {
            if (src.Channels() == 1)
            {
                return src;
            }
            Mat gray = new Mat();
            Cv2.CvtColor(src, gray, ColorConversionCodes.BGR2GRAY);
            return gray;
        }
    }
}
