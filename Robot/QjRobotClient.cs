using System;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Net.Sockets;
using System.Text;
using System.Text.RegularExpressions;

namespace CupDimpleStereo
{
    /// <summary>
    /// 钱江控制器 C2 直角坐标:X/Y/Z(mm), A/B/C(deg)。
    /// 与现有手眼输入一致,ABC 按动轴 XYZ(等价定轴 ZYX)解释。
    /// </summary>
    public sealed class QjCartesianPose
    {
        public double X;
        public double Y;
        public double Z;
        public double A;
        public double B;
        public double C;
    }

    /// <summary>
    /// 钱江机械臂只读 TCP 客户端。每次读取使用独立短连接,只发送 @C2&,不发送运动/写入指令。
    /// 协议与 TomicVisionControl/Tools/handeye.py 的实机兼容读取保持一致。
    /// </summary>
    public static class QjRobotClient
    {
        private const int MaxReplyBytes = 64 * 1024;
        private const int IdleReadMs = 60;

        public static QjCartesianPose ReadCurrentCartesian(string host, int port, int timeoutMs)
        {
            if (string.IsNullOrWhiteSpace(host))
            {
                throw new ArgumentException("机械臂 IP 不能为空", "host");
            }
            if (port < 1 || port > 65535)
            {
                throw new ArgumentOutOfRangeException("port", "机械臂端口必须在 1~65535 之间");
            }
            if (timeoutMs <= 0)
            {
                throw new ArgumentOutOfRangeException("timeoutMs", "读取超时必须大于 0");
            }

            using (TcpClient client = new TcpClient())
            {
                ConnectWithTimeout(client, host.Trim(), port, timeoutMs);
                client.NoDelay = true;
                using (NetworkStream stream = client.GetStream())
                {
                    stream.WriteTimeout = timeoutMs;
                    byte[] command = Encoding.ASCII.GetBytes("@C2&");
                    stream.Write(command, 0, command.Length);
                    string reply = ReadReply(stream, timeoutMs);
                    return ParseCartesian(reply);
                }
            }
        }

        // ch: 单独公开解析器,便于用 SDK 样本和实机原始回报做无硬件自检。
        public static QjCartesianPose ParseCartesian(string reply)
        {
            if (string.IsNullOrWhiteSpace(reply))
            {
                throw new FormatException("控制器未返回 C2 数据");
            }

            Match code = Regex.Match(reply, @"@Acode=(\d+)&", RegexOptions.IgnoreCase);
            if (code.Success)
            {
                int value = int.Parse(code.Groups[1].Value, CultureInfo.InvariantCulture);
                if (value != 0)
                {
                    throw new InvalidOperationException("控制器返回错误码 " + value);
                }
            }

            Match match = Regex.Match(reply,
                @"CartesianCoordinates\s*[:=]\s*([^\r\n&;]+)",
                RegexOptions.IgnoreCase);
            if (!match.Success)
            {
                string preview = reply.Length <= 200 ? reply : reply.Substring(0, 200);
                throw new FormatException("C2 回报缺少 CartesianCoordinates: " + preview);
            }

            string[] parts = match.Groups[1].Value.Trim().Split(',');
            // 实机可能额外返回三个外部轴,前六项始终是 X/Y/Z/A/B/C。
            if (parts.Length != 6 && parts.Length != 9)
            {
                throw new FormatException("C2 直角坐标应包含 6 或 9 个数值,实际为 " + parts.Length);
            }

            double[] values = new double[parts.Length];
            for (int i = 0; i < parts.Length; i++)
            {
                if (!double.TryParse(parts[i].Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out values[i])
                    || double.IsNaN(values[i]) || double.IsInfinity(values[i]))
                {
                    throw new FormatException("C2 直角坐标包含无效数值: " + parts[i]);
                }
            }

            return new QjCartesianPose
            {
                X = values[0], Y = values[1], Z = values[2],
                A = values[3], B = values[4], C = values[5]
            };
        }

        /// <summary>
        /// 由 C2 读取的 E0/法兰→基座位姿,叠加 E1 相对 E0 的工具偏移,
        /// 返回 E1 工具→基座位姿。ABC 均为动轴 XYZ(定轴 ZYX),单位度。
        /// T_E1→base = T_E0→base · T_E1→E0。
        /// </summary>
        public static QjCartesianPose ComposeToolToBase(QjCartesianPose e0Pose,
            double toolX, double toolY, double toolZ, double toolA, double toolB, double toolC)
        {
            if (e0Pose == null)
            {
                throw new ArgumentNullException("e0Pose");
            }
            double[,] e0R = new double[3,3];
            double[,] toolR = new double[3,3];
            double[,] resultR = new double[3,3];
            double[] resultT = new double[3];
            HandEyeCalibrator.EulerToR(e0Pose.A, e0Pose.B, e0Pose.C, e0R);
            HandEyeCalibrator.EulerToR(toolA, toolB, toolC, toolR);
            double[] e0T = { e0Pose.X, e0Pose.Y, e0Pose.Z };
            double[] toolT = { toolX, toolY, toolZ };
            HandEyeCalibrator.Compose(e0R, e0T, toolR, toolT, resultR, resultT);

            double a, b, c;
            HandEyeCalibrator.RToEuler(resultR, out a, out b, out c);
            return new QjCartesianPose {
                X = resultT[0], Y = resultT[1], Z = resultT[2],
                A = a, B = b, C = c
            };
        }

        private static void ConnectWithTimeout(TcpClient client, string host, int port, int timeoutMs)
        {
            IAsyncResult ar = client.BeginConnect(host, port, null, null);
            try
            {
                if (!ar.AsyncWaitHandle.WaitOne(timeoutMs))
                {
                    client.Close();
                    throw new TimeoutException("连接机械臂超时(" + host + ":" + port + ")");
                }
                client.EndConnect(ar);
            }
            finally
            {
                ar.AsyncWaitHandle.Close();
            }
        }

        private static string ReadReply(NetworkStream stream, int timeoutMs)
        {
            Stopwatch watch = Stopwatch.StartNew();
            byte[] buffer = new byte[4096];
            using (MemoryStream received = new MemoryStream())
            {
                while (received.Length < MaxReplyBytes)
                {
                    int remaining = timeoutMs - (int)Math.Min(int.MaxValue, watch.ElapsedMilliseconds);
                    if (remaining <= 0)
                    {
                        break;
                    }
                    stream.ReadTimeout = received.Length == 0
                        ? remaining
                        : Math.Min(IdleReadMs, remaining);
                    int count;
                    try
                    {
                        int wanted = (int)Math.Min(buffer.Length, MaxReplyBytes - received.Length);
                        count = stream.Read(buffer, 0, wanted);
                    }
                    catch (IOException ex)
                    {
                        // 某些实机回报没有 & 或换行:已有数据后以短暂静默作为报文结束。
                        if (received.Length > 0 && IsTimeout(ex))
                        {
                            break;
                        }
                        throw;
                    }
                    if (count <= 0)
                    {
                        break;
                    }
                    received.Write(buffer, 0, count);
                    string text = Encoding.ASCII.GetString(received.GetBuffer(), 0, (int)received.Length);
                    if (HasCompleteCartesianFrame(text) || HasControllerCodeFrame(text))
                    {
                        break;
                    }
                }
                if (received.Length == 0)
                {
                    throw new TimeoutException("等待机械臂 C2 应答超时");
                }
                return Encoding.ASCII.GetString(received.GetBuffer(), 0, (int)received.Length);
            }
        }

        private static bool HasCompleteCartesianFrame(string text)
        {
            int start = text.IndexOf("CartesianCoordinates", StringComparison.OrdinalIgnoreCase);
            if (start < 0)
            {
                return false;
            }
            return text.IndexOf('&', start) >= 0 || text.IndexOf('\n', start) >= 0;
        }

        private static bool HasControllerCodeFrame(string text)
        {
            Match match = Regex.Match(text, @"@Acode=(\d+)&", RegexOptions.IgnoreCase);
            // 成功回码后可能仍有数据帧;只有明确错误回码才提前结束接收。
            return match.Success && int.Parse(match.Groups[1].Value, CultureInfo.InvariantCulture) != 0;
        }

        private static bool IsTimeout(IOException ex)
        {
            SocketException socket = ex.InnerException as SocketException;
            return socket != null && socket.SocketErrorCode == SocketError.TimedOut;
        }
    }
}
