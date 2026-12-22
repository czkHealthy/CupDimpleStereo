using System;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Net.Sockets;
using System.Text;
using System.Text.RegularExpressions;
using System.Threading;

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
    /// 钱江机械臂只读 TCP 客户端。每次读取使用独立短连接；先发 @A& 查状态、@A1& 关闭自动上送，
    /// 再发 @C2& 读取直角坐标。不发送运动/写入指令。
    /// 协议与 TomicVisionControl/Tools/handeye.py 的实机兼容读取保持一致。
    /// </summary>
    public static class QjRobotClient
    {
        private const int MaxReplyBytes = 64 * 1024;
        private const int HandshakeDelayMs = 20;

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

            try
            {
                return ReadOnce(host.Trim(), port, timeoutMs);
            }
            catch (Exception)
            {
                // 控制器偶尔会把自动上送的状态帧和 C2 应答混在一起；重连一次通常可恢复。
                Thread.Sleep(120);
                try
                {
                    return ReadOnce(host.Trim(), port, timeoutMs);
                }
                catch (Exception second)
                {
                    throw new InvalidOperationException(
                        "读取机械臂位姿失败（已重试）: " + second.Message, second);
                }
            }
        }

        private static QjCartesianPose ReadOnce(string host, int port, int timeoutMs)
        {
            using (TcpClient client = new TcpClient())
            {
                ConnectWithTimeout(client, host, port, timeoutMs);
                client.NoDelay = true;
                using (NetworkStream stream = client.GetStream())
                {
                    stream.WriteTimeout = timeoutMs;
                    // 与 qj-sdk 的握手顺序一致：先查状态，再关闭自动上送，最后读 C2。
                    // 自动上送的 @A... 状态帧会混进 C2 应答，是之前解析失败的主要原因。
                    byte[] status = Encoding.ASCII.GetBytes("@A&");
                    byte[] autoSendOff = Encoding.ASCII.GetBytes("@A1&");
                    byte[] command = Encoding.ASCII.GetBytes("@C2&");
                    stream.Write(status, 0, status.Length);
                    Thread.Sleep(HandshakeDelayMs);
                    stream.Write(autoSendOff, 0, autoSendOff.Length);
                    Thread.Sleep(HandshakeDelayMs);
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
            int codeValue = -1;
            if (code.Success)
            {
                codeValue = int.Parse(code.Groups[1].Value, CultureInfo.InvariantCulture);
            }

            QjCartesianPose pose;
            string error;
            if (TryParseCartesian(reply, out pose, out error))
            {
                return pose;
            }

            if (codeValue > 0)
            {
                throw new InvalidOperationException(
                    "控制器返回错误码 " + codeValue + "；原始回报: " + Preview(reply));
            }
            throw new FormatException("C2 直角坐标解析失败: " + error + "；原始回报: " + Preview(reply));
        }

        private static bool TryParseCartesian(string reply, out QjCartesianPose pose, out string error)
        {
            pose = null;
            error = "";
            Match match = Regex.Match(reply,
                @"CartesianCoordinates\s*[:=]\s*([^@&\r\n;]+)",
                RegexOptions.IgnoreCase);
            if (!match.Success)
            {
                error = "缺少 CartesianCoordinates";
                return false;
            }

            string body = match.Groups[1].Value.Trim();
            if (body.Length == 0)
            {
                error = "CartesianCoordinates 为空";
                return false;
            }

            double[] values = null;
            string[] parts = body.Split(',');
            if (parts.Length == 6 || parts.Length == 9)
            {
                values = new double[parts.Length];
                for (int i = 0; i < parts.Length; i++)
                {
                    if (!double.TryParse(parts[i].Trim(), NumberStyles.Float,
                            CultureInfo.InvariantCulture, out values[i])
                        || double.IsNaN(values[i]) || double.IsInfinity(values[i]))
                    {
                        values = null;
                        break;
                    }
                }
            }

            // 有些固件不用逗号分隔；按数值扫描，取前 6 个。
            if (values == null)
            {
                MatchCollection numbers = Regex.Matches(body,
                    @"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?",
                    RegexOptions.CultureInvariant);
                if (numbers.Count < 6)
                {
                    error = "有效数值不足: " + body;
                    return false;
                }
                values = new double[numbers.Count];
                for (int i = 0; i < numbers.Count; i++)
                {
                    if (!double.TryParse(numbers[i].Value, NumberStyles.Float,
                            CultureInfo.InvariantCulture, out values[i])
                        || double.IsNaN(values[i]) || double.IsInfinity(values[i]))
                    {
                        error = "包含无效数值: " + numbers[i].Value;
                        return false;
                    }
                }
            }

            if (values.Length < 6)
            {
                error = "需要至少 6 个数值，实际 " + values.Length;
                return false;
            }

            pose = new QjCartesianPose
            {
                X = values[0], Y = values[1], Z = values[2],
                A = values[3], B = values[4], C = values[5]
            };
            return true;
        }

        private static string Preview(string text)
        {
            if (string.IsNullOrEmpty(text)) return "";
            return text.Length <= 300 ? text : text.Substring(0, 300);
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
                    stream.ReadTimeout = remaining;
                    int count;
                    try
                    {
                        int wanted = (int)Math.Min(buffer.Length, MaxReplyBytes - received.Length);
                        count = stream.Read(buffer, 0, wanted);
                    }
                    catch (IOException ex)
                    {
                        // 已经有部分数据时,超时视为报文结束;完整与否交给 ParseCartesian 判断。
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
                    QjCartesianPose ignored;
                    string ignoredError;
                    if (TryParseCartesian(text, out ignored, out ignoredError))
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

        private static bool IsTimeout(IOException ex)
        {
            SocketException socket = ex.InnerException as SocketException;
            return socket != null && socket.SocketErrorCode == SocketError.TimedOut;
        }
    }
}
