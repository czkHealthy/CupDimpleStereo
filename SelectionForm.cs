using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using OpenCvSharp;
using HE = CupDimpleStereo.HandEyeCalibrator;

namespace CupDimpleStereo
{
    public partial class MainForm
    {
        private Button restorePool;
        private List<HandEyePoseRecord> previousPool;

        private void OnRestorePool(object sender, EventArgs e)
        {
            if (previousPool==null) return;
            foreach (var p in previousPool)
                if (m_hePoses.Contains(p)) omitted.Remove(p);
            previousPool=null;
            RefreshVerificationPage();
            RefreshPoses();
            Notice("已重新勾选上次的候选记录，当前手眼矩阵保持不变。");
        }

        private string TargetFile { get { return Path.Combine(BaseDir,"handeye_reference.txt"); } }

        private NumericUpDown[] ReferenceFields()
        {
            return new[] {m_numVerifyPixelLx,m_numVerifyPixelLy,m_numVerifyPixelRx,m_numVerifyPixelRy,
                m_numVerifyPoseX,m_numVerifyPoseY,m_numVerifyPoseZ,m_numVerifyPoseA,m_numVerifyPoseB,m_numVerifyPoseC};
        }

        internal static double[] ParseCoordinates(string text, int count)
        {
            string[] parts=text.Split(new[] {' ', '\t','\r','\n',',','，','(',')','（','）',';','；'},
                StringSplitOptions.RemoveEmptyEntries);
            var values=new double[count];
            if (parts.Length!=count) throw new InvalidDataException("需要 "+count+" 个数值，请用空格或逗号分隔。");
            for (int i=0; i<count; i++)
                if (!double.TryParse(parts[i],NumberStyles.Float,CultureInfo.InvariantCulture,out values[i])
                    || double.IsInfinity(values[i]) || double.IsNaN(values[i]))
                    throw new InvalidDataException("坐标无效，请用小数点输入有限数值。");
            return values;
        }

        private static string Triplet(double[] point)
        {
            return string.Join("   ",point.Select(x=>x.ToString("0.######",CultureInfo.InvariantCulture)));
        }

        private double[] ResolveReference(bool allowSaved, out double[] obs, out bool saved)
        {
            if (Scene!=HE.CaseEyeInHand || m_cmbHandEyeCam.SelectedIndex!=0)
                throw new InvalidDataException("请选择眼在手和左相机。");
            var fields=ReferenceFields();
            obs=fields.Select(v=>(double)v.Value).ToArray();
            saved=allowSaved && obs.Take(4).All(x=>x==0) && File.Exists(TargetFile);
            if (saved)
            {
                string[] lines=File.ReadAllLines(TargetFile);
                if (lines.Length!=2 || lines[0]!=EndFrame())
                    throw new InvalidDataException("已记住的参考点与当前工具不符，请填入对应的像素和位姿。");
                obs=ParseCoordinates(lines[1],10);
            }
            for (int i=0; i<fields.Length; i++)
                if (obs[i]<(double)fields[i].Minimum || obs[i]>(double)fields[i].Maximum)
                    throw new InvalidDataException("参考点数据超出输入范围。");
            var data=m_calib;
            if (!HasStereoParameters())
                throw new InvalidDataException("请先加载完整的双目标定。");
            if ((obs[0]==0 && obs[1]==0) || (obs[2]==0 && obs[3]==0) || obs.Skip(4).All(x=>x==0))
                throw new InvalidDataException("请填写同一目标的左右原始像素和对应末端位姿。");
            for (int i=0; i<4; i++)
            {
                int bound=i%2==0 ? data.ImageSize.Width : data.ImageSize.Height;
                if (bound>0 && obs[i]>=bound) throw new InvalidDataException("像素超出当前双目标定的图像尺寸。");
            }
            Point3d p;
            if (!StereoCalibrator.TriangulatePoint(new Point2d(obs[0],obs[1]),new Point2d(obs[2],obs[3]),data,out p)
                || p.Z<=0 || !IsFinitePoint(new[]{p.X,p.Y,p.Z}))
                throw new InvalidDataException("双目三角化失败，请检查像素对应关系。");
            return new[]{p.X,p.Y,p.Z};
        }

        private void OnRememberTarget(object sender,EventArgs e)
        {
            try
            {
                double[] obs;
                bool saved;
                ResolveReference(false,out obs,out saved);
                File.WriteAllLines(TargetFile,new[]{EndFrame(),Triplet(obs)});
                Notice("已记住这组像素和验证末端位姿。下次像素框全为零时筛选会使用它。");
            }
            catch (Exception ex) { Notice("记录参考点失败  "+ex.Message); }
        }

        private void OnSelectTarget(object sender,EventArgs e)
        {
            if (m_busy) return;
            try
            {
                m_lstHePoses.EndEdit();
                double[] obs;
                bool saved;
                var camera=ResolveReference(true,out obs,out saved);
                var pool=m_hePoses.FindAll(Active);
                if (pool.Count<5 || pool.Count>26) throw new InvalidDataException("请勾选 5 至 26 组有效记录作为候选。");
                if (pool.Any(p=>p.Frame!=EndFrame())) throw new InvalidDataException("请核对连接设置中的 E0/E1 与工具偏移，只勾选匹配的位姿。");
                ShowSelection(pool,obs,camera,saved);
            }
            catch (Exception ex) { Notice("无法筛选  "+ex.Message); }
        }

        private void ShowSelection(List<HandEyePoseRecord> pool,double[] obs,double[] camera,bool saved)
        {
            var end=obs.Skip(4).ToArray();
            var indices=pool.Select(p=>m_hePoses.IndexOf(p)+1).ToArray();
            Func<HE.Selection,string> numbers=f=>string.Join(" ",f.Indices.Select(i=>indices[i]));
            using (var view=new Form { Text="按实测基座坐标筛选手眼组合", Font=Font, BackColor=Color.White,
                StartPosition=FormStartPosition.CenterParent, AutoScaleMode=AutoScaleMode.None,
                ClientSize=new System.Drawing.Size(980,586), MinimumSize=new System.Drawing.Size(880,570),
                MinimizeBox=false, ShowInTaskbar=false, Padding=new Padding(18,10,18,14) })
            {
                var panel=new TableLayoutPanel {Dock=DockStyle.Fill,ColumnCount=1,RowCount=9};
                view.Controls.Add(panel);
                foreach (int h in new[]{32,52,30,44,36,0,40,44,46})
                    panel.RowStyles.Add(h==0 ? new RowStyle(SizeType.Percent,100) : new RowStyle(SizeType.Absolute,h));
                var source=Caption((saved ? "已记住的参考点" : "当前验证页")+
                    "    ·    左右像素   "+Triplet(obs.Take(4).ToArray())+"    ·    已勾选 "+pool.Count+" 组",Accent);
                panel.Controls.Add(source,0,0);
                panel.Controls.Add(Caption("验证末端 XYZ / ABC    "+Triplet(end)+Environment.NewLine+
                    "左相机 XYZ    "+Triplet(camera)+" mm     ·     使用当前双目标定和左相机内参",Ink),0,1);
                panel.Controls.Add(Caption("该目标的实测基座 X、Y、Z（mm）    可直接粘贴三个数，用空格或逗号分隔",Ink),0,2);
                var input=new TextBox {Dock=DockStyle.Fill, Font=heading,Margin=new Padding(3,7,10,4)};
                var start=ActionButton("开始筛选",null);
                StyleButton(start,true);
                var actions=new TableLayoutPanel {Dock=DockStyle.Fill,ColumnCount=2,Margin=Padding.Empty};
                actions.ColumnStyles.Add(new ColumnStyle(SizeType.Percent,100));
                actions.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute,165));
                actions.Controls.Add(input,0,0);
                actions.Controls.Add(start,1,0);
                panel.Controls.Add(actions,0,3);
                var status=Caption("请核对上方像素和位姿属于同一次测量。筛选不会改写标定文件。",Muted);
                panel.Controls.Add(status,0,4);
                var grid=new DataGridView {Dock=DockStyle.Fill,ReadOnly=true,AutoGenerateColumns=false,
                    AllowUserToAddRows=false, AllowUserToDeleteRows=false, AllowUserToResizeRows=false,
                    RowHeadersVisible=false, BackgroundColor=Color.White,BorderStyle=BorderStyle.FixedSingle,
                    MultiSelect=false,SelectionMode=DataGridViewSelectionMode.FullRowSelect,
                    ColumnHeadersHeight=32,EnableHeadersVisualStyles=false,GridColor=Line};
                grid.RowTemplate.Height=29;
                grid.DefaultCellStyle.SelectionBackColor=Mint;
                grid.DefaultCellStyle.SelectionForeColor=Ink;
                grid.ColumnHeadersDefaultCellStyle.BackColor=Paper;
                string[] titles={"方案","组数","三维误差 mm","留一 RMS mm","最大漂移 mm","重投影 px","勾选编号"};
                int[] widths={68,55,116,120,120,100,230};
                for (int i=0; i<titles.Length; i++)
                    grid.Columns.Add(new DataGridViewTextBoxColumn {HeaderText=titles[i],Width=widths[i],
                        SortMode=DataGridViewColumnSortMode.NotSortable,
                        AutoSizeMode=i==6 ? DataGridViewAutoSizeColumnMode.Fill : DataGridViewAutoSizeColumnMode.None});
                panel.Controls.Add(grid,0,5);
                var detail=Caption("",Ink);
                panel.Controls.Add(detail,0,6);
                panel.Controls.Add(Caption("在距最小误差 0.05 mm 内优先兼顾留一误差与删一组后的最大三维漂移。仅对候选精算，单点吻合不能保证全空间精度。",Muted),0,7);
                var apply=ActionButton("应用选中组合（暂不保存）",null);
                var close=ActionButton("关闭",null);
                StyleButton(apply,true);
                apply.Enabled=false;
                panel.Controls.Add(Strip(apply,close),0,8);
                CancellationTokenSource running=null;
                HE.Selection chosen=null;
                double[] target=null;
                grid.SelectionChanged+=delegate {
                    var f=grid.SelectedRows.Count==0 ? null : grid.SelectedRows[0].Tag as HE.Selection;
                    apply.Enabled=f!=null;
                    detail.Text=f==null ? "" : "预测基座    "+Triplet(f.Predicted)+" mm        偏差 ΔXYZ    "+
                        Triplet(f.Predicted.Zip(target,(a,b)=>a-b).ToArray())+" mm";
                };
                input.TextChanged+=delegate { grid.Rows.Clear(); apply.Enabled=false; detail.Text=""; status.Text="输入已变化，请开始筛选。"; };
                view.FormClosing+=(s,e)=>{ if (running!=null) {e.Cancel=true; running.Cancel(); status.Text="正在取消…";} };
                close.Click+=delegate {view.Close();};
                apply.Click+=delegate {
                    if (running!=null || grid.SelectedRows.Count!=1) return;
                    chosen=grid.SelectedRows[0].Tag as HE.Selection;
                    view.Close();
                };
                start.Click+=async delegate {
                    if (running!=null) return;
                    status.ForeColor=Muted;
                    grid.Rows.Clear();
                    apply.Enabled=false;
                    try
                    {
                        target=ParseCoordinates(input.Text,3);
                        running=new CancellationTokenSource();
                        var current=running;
                        start.Enabled=input.Enabled=false;
                        close.Text="取消筛选";
                        status.Text="正在准备位姿…";
                        var update=new Progress<string>(s=>{ if (running==current) status.Text=s; });
                        var fits=await Task.Run(()=>HE.SelectByTarget(pool,m_calib.K1,m_calib.D1,
                            camera,end,target,current.Token,update));
                        current.Token.ThrowIfCancellationRequested();
                        int rank=0;
                        foreach (var f in fits)
                        {
                            var r=f.Run.Result;
                            int row=grid.Rows.Add(++rank==1 ? "推荐" : rank.ToString(),f.Indices.Length,
                                FormatMetric(f.Error),FormatMetric(r.HoldoutRms),FormatMetric(f.Drift),
                                FormatMetric(r.ReprojectionRmsPx),numbers(f));
                            grid.Rows[row].Tag=f;
                        }
                        grid.ClearSelection();
                        grid.CurrentCell=grid.Rows[0].Cells[0];
                        grid.Rows[0].Selected=true;
                        status.ForeColor=fits[0].Error>1 ? Amber : Accent;
                        status.Text="通过复核 "+fits.Count+" 组方案    ·    最小三维误差 "+FormatMetric(fits.Min(f=>f.Error))+
                            " mm"+(fits[0].Error>1 ? "    ·    偏差较大，请核对参考点和位姿" : "");
                    }
                    catch (OperationCanceledException) { status.Text="已取消，当前手眼结果未改变。"; }
                    catch (Exception ex) { status.Text=ex.GetBaseException().Message; status.ForeColor=Amber; }
                    finally
                    {
                        if (running!=null) running.Dispose();
                        running=null;
                        start.Enabled=input.Enabled=true;
                        close.Text="关闭";
                    }
                };
                view.AcceptButton=start;
                view.Shown+=delegate {input.Focus();};
                view.ShowDialog(this);
                if (chosen==null) return;
                ApplySelection(pool,chosen,obs);
                Log("实测基座 XYZ "+Triplet(target)+"    像素与验证位姿 "+Triplet(obs));
                Notice("已应用组合 "+numbers(chosen)+"    三维误差 "+FormatMetric(chosen.Error)+" mm，尚未保存");
            }
        }

        private void ApplySelection(List<HandEyePoseRecord> pool, HE.Selection fit, double[] obs)
        {
            var fields=ReferenceFields();
            for (int i=0; i<fields.Length; i++) fields[i].Value=(decimal)obs[i];
            previousPool=pool;
            RefreshVerificationPage();
            foreach (var p in pool) omitted.Add(p);
            foreach (int i in fit.Indices) omitted.Remove(pool[i]);
            m_intrinsic.SelectedIndex=0;
            m_cmbHeMethod.SelectedIndex=HE.MethodAuto;
            objective.SelectedIndex=(int)HE.Objective.Pixels;
            validate.Checked=true;
            RefreshPoses();
            var result=fit.Run.Result;
            result.Source="current / Pixels / XYZ";
            m_handEye[Scene]=result;
            for (int j=0; j<fit.Indices.Length; j++)
            {
                int row=m_hePoses.IndexOf(pool[fit.Indices[j]]);
                m_lstHePoses.Rows[row].Cells[4].Value=FormatMetric(fit.Run.Residuals[j]);
                m_lstHePoses.Rows[row].Cells[5].Value=FormatMetric(fit.Run.Holdout[j]);
            }
            largestHoldout=fit.Run.Holdout.Max();
            UpdateHeStatus();
            OnVerifyPixels(this,EventArgs.Empty);
        }
    }
}
