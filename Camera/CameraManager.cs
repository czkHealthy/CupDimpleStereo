using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using System.Threading;
using MvCamCtrl.NET;
using OpenCvSharp;

namespace CupDimpleStereo
{
    /// <summary>
    /// 枚举到的相机设备信息
    /// </summary>
    public class CameraDevInfo
    {
        public int Index = 0;
        public string Serial = "";
        public string Model = "";
        public string Address = "";
        public MyCamera.MV_CC_DEVICE_INFO DevInfo;
    }

    /// <summary>
    /// 单台相机采集单元:注册回调收帧,缓存最新一帧。
    /// 回调运行在 SDK 线程,只做数据拷贝;取图/处理在 UI 线程。
    /// </summary>
    public class CameraUnit
    {
        public MyCamera Device = new MyCamera();
        public MyCamera.cbOutputExdelegate CallbackDelegate; // 必须持有引用,防止被 GC
        public bool Opened = false;
        public bool TriggerEnabled = false;  // true: 软触发模式; false: 连续模式
        public string Serial = "";
        public string Model = "";

        private object m_lock = new object();
        private byte[] m_buf = null;
        private int m_width = 0;
        private int m_height = 0;
        private int m_frameLen = 0;
        private uint m_frameNum = 0;
        private MyCamera.MvGvspPixelType m_pixelType = MyCamera.MvGvspPixelType.PixelType_Gvsp_Undefined;

        // SDK 像素转换缓冲(10bit/YUV 等格式转 Mono8 用)
        private IntPtr m_pConvertBuf = IntPtr.Zero;
        private uint m_convertBufSize = 0;

        // ch: 取图回调 | en: Image callback (runs on SDK thread)
        public void OnFrame(IntPtr pData, ref MyCamera.MV_FRAME_OUT_INFO_EX stFrameInfo, IntPtr pUser)
        {
            int len = (int)stFrameInfo.nFrameLen;
            if (len <= 0)
            {
                len = (int)stFrameInfo.nWidth * (int)stFrameInfo.nHeight * ChannelCount(stFrameInfo.enPixelType);
            }
            lock (m_lock)
            {
                if (m_buf == null || m_buf.Length < len)
                {
                    m_buf = new byte[len];
                }
                Marshal.Copy(pData, m_buf, 0, len);
                m_width = stFrameInfo.nWidth;
                m_height = stFrameInfo.nHeight;
                m_frameLen = len;
                m_frameNum = stFrameInfo.nFrameNum;
                m_pixelType = stFrameInfo.enPixelType;
            }
        }

        /// <summary>
        /// 取最新一帧的拷贝(线程安全)
        /// </summary>
        public bool GetSnapshot(out byte[] buf, out int width, out int height, out MyCamera.MvGvspPixelType pixelType, out uint frameNum)
        {
            lock (m_lock)
            {
                if (m_buf == null || m_frameLen <= 0)
                {
                    buf = null; width = 0; height = 0; pixelType = MyCamera.MvGvspPixelType.PixelType_Gvsp_Undefined; frameNum = 0;
                    return false;
                }
                buf = new byte[m_frameLen];
                Array.Copy(m_buf, buf, m_frameLen);
                width = m_width;
                height = m_height;
                pixelType = m_pixelType;
                frameNum = m_frameNum;
                return true;
            }
        }

        public uint LastFrameNum
        {
            get { lock (m_lock) { return m_frameNum; } }
        }

        // ch: 最新帧的像素格式/尺寸(诊断用)
        public MyCamera.MvGvspPixelType LastPixelType
        {
            get { lock (m_lock) { return m_pixelType; } }
        }

        public int LastWidth
        {
            get { lock (m_lock) { return m_width; } }
        }

        public int LastHeight
        {
            get { lock (m_lock) { return m_height; } }
        }

        /// <summary>
        /// 等待帧号超过 afterFrameNum 的新帧(标定采集同步用)
        /// </summary>
        public bool WaitNewFrame(uint afterFrameNum, int timeoutMs)
        {
            int waited = 0;
            while (waited < timeoutMs)
            {
                if (LastFrameNum > afterFrameNum)
                {
                    return true;
                }
                Thread.Sleep(10);
                waited += 10;
            }
            return false;
        }

        private static int ChannelCount(MyCamera.MvGvspPixelType pt)
        {
            if (pt == MyCamera.MvGvspPixelType.PixelType_Gvsp_RGB8_Packed ||
                pt == MyCamera.MvGvspPixelType.PixelType_Gvsp_BGR8_Packed)
            {
                return 3;
            }
            return 1;
        }

        /// <summary>
        /// 最新一帧 → OpenCV Mat(统一转成 BGR 彩色或 Mono8 灰度)。
        /// 返回 null 表示无帧或转换失败。
        /// </summary>
        public Mat GetMat()
        {
            byte[] buf;
            int w, h;
            uint fn;
            MyCamera.MvGvspPixelType pt;
            if (!GetSnapshot(out buf, out w, out h, out pt, out fn))
            {
                return null;
            }
            try
            {
                if (pt == MyCamera.MvGvspPixelType.PixelType_Gvsp_Mono8)
                {
                    // 灰度,直接拷贝进 Mat
                    Mat m = new Mat(h, w, MatType.CV_8UC1);
                    Marshal.Copy(buf, 0, m.Data, buf.Length);
                    return m;
                }
                else if (pt == MyCamera.MvGvspPixelType.PixelType_Gvsp_BayerRG8 ||
                         pt == MyCamera.MvGvspPixelType.PixelType_Gvsp_BayerGR8 ||
                         pt == MyCamera.MvGvspPixelType.PixelType_Gvsp_BayerGB8 ||
                         pt == MyCamera.MvGvspPixelType.PixelType_Gvsp_BayerBG8)
                {
                    // Bayer → BGR
                    Mat bayer = new Mat(h, w, MatType.CV_8UC1);
                    Marshal.Copy(buf, 0, bayer.Data, buf.Length);
                    Mat bgr = new Mat();
                    ColorConversionCodes code;
                    if (pt == MyCamera.MvGvspPixelType.PixelType_Gvsp_BayerRG8) code = ColorConversionCodes.BayerRG2BGR;
                    else if (pt == MyCamera.MvGvspPixelType.PixelType_Gvsp_BayerGR8) code = ColorConversionCodes.BayerGR2BGR;
                    else if (pt == MyCamera.MvGvspPixelType.PixelType_Gvsp_BayerGB8) code = ColorConversionCodes.BayerGB2BGR;
                    else code = ColorConversionCodes.BayerBG2BGR;
                    Cv2.CvtColor(bayer, bgr, code);
                    bayer.Dispose();
                    return bgr;
                }
                else if (pt == MyCamera.MvGvspPixelType.PixelType_Gvsp_BGR8_Packed)
                {
                    Mat m = new Mat(h, w, MatType.CV_8UC3);
                    Marshal.Copy(buf, 0, m.Data, buf.Length);
                    return m;
                }
                else if (pt == MyCamera.MvGvspPixelType.PixelType_Gvsp_RGB8_Packed)
                {
                    Mat rgb = new Mat(h, w, MatType.CV_8UC3);
                    Marshal.Copy(buf, 0, rgb.Data, buf.Length);
                    Mat bgr = new Mat();
                    Cv2.CvtColor(rgb, bgr, ColorConversionCodes.RGB2BGR);
                    rgb.Dispose();
                    return bgr;
                }
                else
                {
                    // 其他格式(10bit/12bit/YUV 等)走 SDK 转换 → Mono8 灰度
                    return ConvertToMono8(buf, w, h, pt);
                }
            }
            catch (Exception)
            {
                return null;
            }
        }

        private Mat ConvertToMono8(byte[] src, int w, int h, MyCamera.MvGvspPixelType pt)
        {
            uint need = (uint)(w * h);
            lock (m_lock)
            {
                if (m_pConvertBuf == IntPtr.Zero || m_convertBufSize < need)
                {
                    if (m_pConvertBuf != IntPtr.Zero)
                    {
                        Marshal.FreeHGlobal(m_pConvertBuf);
                    }
                    m_pConvertBuf = Marshal.AllocHGlobal((int)need);
                    m_convertBufSize = need;
                }
            }
            MyCamera.MV_PIXEL_CONVERT_PARAM param = new MyCamera.MV_PIXEL_CONVERT_PARAM();
            param.nWidth = (ushort)w;
            param.nHeight = (ushort)h;
            GCHandle hSrc = GCHandle.Alloc(src, GCHandleType.Pinned);
            try
            {
                param.pSrcData = hSrc.AddrOfPinnedObject();
                param.nSrcDataLen = (uint)src.Length;
                param.enSrcPixelType = pt;
                param.enDstPixelType = MyCamera.MvGvspPixelType.PixelType_Gvsp_Mono8;
                param.pDstBuffer = m_pConvertBuf;
                param.nDstBufferSize = need;
                int nRet = Device.MV_CC_ConvertPixelType_NET(ref param);
                if (nRet != MyCamera.MV_OK)
                {
                    return null;
                }
                byte[] outData = new byte[need];
                Marshal.Copy(m_pConvertBuf, outData, 0, (int)need);
                Mat m = new Mat(h, w, MatType.CV_8UC1);
                Marshal.Copy(outData, 0, m.Data, (int)need);
                return m;
            }
            finally
            {
                hSrc.Free();
            }
        }

        public void Release()
        {
            lock (m_lock)
            {
                if (m_pConvertBuf != IntPtr.Zero)
                {
                    Marshal.FreeHGlobal(m_pConvertBuf);
                    m_pConvertBuf = IntPtr.Zero;
                    m_convertBufSize = 0;
                }
            }
        }
    }

    /// <summary>
    /// 双相机管理:枚举、打开/关闭、软触发、参数设置、存图。
    /// </summary>
    public class CameraManager
    {
        public List<CameraDevInfo> DeviceList = new List<CameraDevInfo>();
        private MyCamera.MV_CC_DEVICE_INFO_LIST m_devList = new MyCamera.MV_CC_DEVICE_INFO_LIST();
        public CameraUnit Left = new CameraUnit();
        public CameraUnit Right = new CameraUnit();
        public bool SdkInited = false;

        // ch: 初始化 SDK | en: Initialize SDK
        public int Initialize()
        {
            if (SdkInited)
            {
                return MyCamera.MV_OK;
            }
            int nRet = MyCamera.MV_CC_Initialize_NET();
            if (nRet == MyCamera.MV_OK)
            {
                SdkInited = true;
            }
            return nRet;
        }

        // ch: 反初始化 SDK | en: Finalize SDK
        public void FinalizeSdk()
        {
            CloseAll();
            if (SdkInited)
            {
                MyCamera.MV_CC_Finalize_NET();
                SdkInited = false;
            }
        }

        // ch: 枚举设备(GigE + USB3) | en: Enum devices
        public int EnumDevices()
        {
            DeviceList.Clear();
            m_devList = new MyCamera.MV_CC_DEVICE_INFO_LIST();
            int nRet = MyCamera.MV_CC_EnumDevices_NET(MyCamera.MV_GIGE_DEVICE | MyCamera.MV_USB_DEVICE, ref m_devList);
            if (nRet != MyCamera.MV_OK)
            {
                return nRet;
            }
            for (int i = 0; i < m_devList.nDeviceNum; i++)
            {
                MyCamera.MV_CC_DEVICE_INFO info = (MyCamera.MV_CC_DEVICE_INFO)Marshal.PtrToStructure(m_devList.pDeviceInfo[i], typeof(MyCamera.MV_CC_DEVICE_INFO));
                CameraDevInfo dev = new CameraDevInfo();
                dev.Index = i;
                dev.DevInfo = info;
                if (info.nTLayerType == MyCamera.MV_GIGE_DEVICE)
                {
                    MyCamera.MV_GIGE_DEVICE_INFO_EX g = (MyCamera.MV_GIGE_DEVICE_INFO_EX)MyCamera.ByteToStruct(info.SpecialInfo.stGigEInfo, typeof(MyCamera.MV_GIGE_DEVICE_INFO_EX));
                    dev.Serial = g.chSerialNumber;
                    dev.Model = g.chModelName;
                    dev.Address = string.Format("{0}.{1}.{2}.{3}",
                        (g.nCurrentIp & 0xff000000) >> 24, (g.nCurrentIp & 0x00ff0000) >> 16,
                        (g.nCurrentIp & 0x0000ff00) >> 8, g.nCurrentIp & 0x000000ff);
                }
                else if (info.nTLayerType == MyCamera.MV_USB_DEVICE)
                {
                    MyCamera.MV_USB3_DEVICE_INFO_EX u = (MyCamera.MV_USB3_DEVICE_INFO_EX)MyCamera.ByteToStruct(info.SpecialInfo.stUsb3VInfo, typeof(MyCamera.MV_USB3_DEVICE_INFO_EX));
                    dev.Serial = u.chSerialNumber;
                    dev.Model = u.chModelName;
                    dev.Address = "USB";
                }
                DeviceList.Add(dev);
            }
            return MyCamera.MV_OK;
        }

        /// <summary>
        /// 按设备列表序号打开相机,注册回调并开启采集(默认软触发模式)。
        /// forceMono8=true 时把像素格式设成黑白;false 保留相机原生格式(彩色)。
        /// </summary>
        public int Open(CameraUnit unit, int devListIndex, bool forceMono8 = true)
        {
            if (unit.Opened)
            {
                return MyCamera.MV_OK;
            }
            if (devListIndex < 0 || devListIndex >= DeviceList.Count)
            {
                return -1;
            }
            CameraDevInfo dev = DeviceList[devListIndex];
            MyCamera.MV_CC_DEVICE_INFO info = dev.DevInfo;

            // ch: 创建设备 | en: Create device
            int nRet = unit.Device.MV_CC_CreateDevice_NET(ref info);
            if (nRet != MyCamera.MV_OK)
            {
                return nRet;
            }

            // ch: 打开设备 | en: Open device
            nRet = unit.Device.MV_CC_OpenDevice_NET();
            if (nRet != MyCamera.MV_OK)
            {
                unit.Device.MV_CC_DestroyDevice_NET();
                return nRet;
            }

            unit.Serial = dev.Serial;
            unit.Model = dev.Model;

            // ch: GigE 探测最优包大小 | en: Detection network optimal package size (GigE only)
            if (info.nTLayerType == MyCamera.MV_GIGE_DEVICE)
            {
                int nPacketSize = unit.Device.MV_CC_GetOptimalPacketSize_NET();
                if (nPacketSize > 0)
                {
                    unit.Device.MV_CC_SetIntValueEx_NET("GevSCPSPacketSize", (uint)nPacketSize);
                }
            }

            // ch: 尽量设成 Mono8(黑白),简化后续处理 | en: Try to set pixel format to Mono8
            if (forceMono8)
            {
                int nRetPf = unit.Device.MV_CC_SetEnumValue_NET("PixelFormat", (uint)MyCamera.MvGvspPixelType.PixelType_Gvsp_Mono8);
                if (nRetPf != MyCamera.MV_OK)
                {
                    // 部分相机不支持,Mono 模式时仍可用原格式
                }
            }

            // ch: 软触发模式:TriggerMode=On, TriggerSource=Software | en: Software trigger mode
            unit.TriggerEnabled = false;
            int nRetTm = unit.Device.MV_CC_SetEnumValue_NET("TriggerMode", 1);
            if (nRetTm == MyCamera.MV_OK)
            {
                int nRetTs = unit.Device.MV_CC_SetEnumValue_NET("TriggerSource", (uint)MyCamera.MV_CAM_TRIGGER_SOURCE.MV_TRIGGER_SOURCE_SOFTWARE);
                if (nRetTs == MyCamera.MV_OK)
                {
                    unit.TriggerEnabled = true;
                }
                else
                {
                    // 软触发源设置失败,退回连续模式
                    unit.Device.MV_CC_SetEnumValue_NET("TriggerMode", 0);
                }
            }

            // ch: 注册回调(回调模式下缓冲归 SDK 所有,必须在回调内拷贝,不能 FreeImageBuffer)
            // en: Register image callback (SDK owns the buffer in callback mode; copy it inside the callback)
            unit.CallbackDelegate = new MyCamera.cbOutputExdelegate(unit.OnFrame);
            nRet = unit.Device.MV_CC_RegisterImageCallBackEx_NET(unit.CallbackDelegate, IntPtr.Zero);
            if (nRet != MyCamera.MV_OK)
            {
                unit.Device.MV_CC_CloseDevice_NET();
                unit.Device.MV_CC_DestroyDevice_NET();
                return nRet;
            }

            // ch: 开启采集 | en: Start grabbing
            nRet = unit.Device.MV_CC_StartGrabbing_NET();
            if (nRet != MyCamera.MV_OK)
            {
                unit.Device.MV_CC_CloseDevice_NET();
                unit.Device.MV_CC_DestroyDevice_NET();
                return nRet;
            }

            unit.Opened = true;
            return MyCamera.MV_OK;
        }

        public void Close(CameraUnit unit)
        {
            if (!unit.Opened)
            {
                return;
            }
            unit.Device.MV_CC_StopGrabbing_NET();
            unit.Device.MV_CC_CloseDevice_NET();
            unit.Device.MV_CC_DestroyDevice_NET();
            unit.Release();
            unit.Opened = false;
        }

        public void CloseAll()
        {
            Close(Left);
            Close(Right);
        }

        // ch: 设置曝光时间(微秒) | en: Set exposure time (us)
        public int SetExposure(CameraUnit unit, float us)
        {
            return unit.Device.MV_CC_SetFloatValue_NET("ExposureTime", us);
        }

        // ch: 设置增益(dB) | en: Set gain (dB)
        public int SetGain(CameraUnit unit, float gain)
        {
            return unit.Device.MV_CC_SetFloatValue_NET("Gain", gain);
        }

        // ch: 读取当前曝光时间(us),失败返回 -1
        public float GetExposure(CameraUnit unit)
        {
            MyCamera.MVCC_FLOATVALUE val = new MyCamera.MVCC_FLOATVALUE();
            int nRet = unit.Device.MV_CC_GetFloatValue_NET("ExposureTime", ref val);
            return nRet == MyCamera.MV_OK ? val.fCurValue : -1f;
        }

        // ch: 读取当前增益(dB),失败返回 -1
        public float GetGain(CameraUnit unit)
        {
            MyCamera.MVCC_FLOATVALUE val = new MyCamera.MVCC_FLOATVALUE();
            int nRet = unit.Device.MV_CC_GetFloatValue_NET("Gain", ref val);
            return nRet == MyCamera.MV_OK ? val.fCurValue : -1f;
        }

        // ch: 自动曝光开关:0=关 1=一次 2=连续
        public int SetAutoExposure(CameraUnit unit, bool on)
        {
            return unit.Device.MV_CC_SetEnumValue_NET("ExposureAuto", on ? 2u : 0u);
        }

        // ch: 软触发一次 | en: Fire software trigger once
        public int TriggerSoftware(CameraUnit unit)
        {
            return unit.Device.MV_CC_SetCommandValue_NET("TriggerSoftware");
        }

        // ch: 切换触发模式:continuous=true → 连续采集(调试用);false → 软触发(标定采集)
        public bool SetTriggerMode(CameraUnit unit, bool continuous)
        {
            if (!unit.Opened)
            {
                return false;
            }
            if (continuous)
            {
                int r = unit.Device.MV_CC_SetEnumValue_NET("TriggerMode", 0);
                unit.TriggerEnabled = false;
                return r == MyCamera.MV_OK;
            }
            int r1 = unit.Device.MV_CC_SetEnumValue_NET("TriggerMode", 1);
            int r2 = unit.Device.MV_CC_SetEnumValue_NET("TriggerSource", (uint)MyCamera.MV_CAM_TRIGGER_SOURCE.MV_TRIGGER_SOURCE_SOFTWARE);
            if (r1 == MyCamera.MV_OK && r2 == MyCamera.MV_OK)
            {
                unit.TriggerEnabled = true;
                return true;
            }
            // 软触发设置失败,退回连续模式
            unit.Device.MV_CC_SetEnumValue_NET("TriggerMode", 0);
            unit.TriggerEnabled = false;
            return false;
        }

        /// <summary>
        /// 把最新一帧存成 BMP(标定采集/故障排查用)
        /// </summary>
        public int SaveLatestBmp(CameraUnit unit, string filePath)
        {
            byte[] buf;
            int w, h;
            uint fn;
            MyCamera.MvGvspPixelType pt;
            if (!unit.GetSnapshot(out buf, out w, out h, out pt, out fn))
            {
                return -1;
            }
            GCHandle hData = GCHandle.Alloc(buf, GCHandleType.Pinned);
            try
            {
                MyCamera.MV_SAVE_IMG_TO_FILE_PARAM param = new MyCamera.MV_SAVE_IMG_TO_FILE_PARAM();
                param.enPixelType = pt;
                param.pData = hData.AddrOfPinnedObject();
                param.nDataLen = (uint)buf.Length;
                param.nWidth = (ushort)w;
                param.nHeight = (ushort)h;
                param.enImageType = MyCamera.MV_SAVE_IAMGE_TYPE.MV_Image_Bmp;
                param.iMethodValue = 2;
                param.pImagePath = filePath;
                param.nRes = new uint[8];
                return unit.Device.MV_CC_SaveImageToFile_NET(ref param);
            }
            finally
            {
                hData.Free();
            }
        }
    }
}
