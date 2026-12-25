using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using OpenCvSharp;

namespace CupDimpleStereo
{
    public static partial class HandEyeCalibrator
    {
        public sealed class Selection
        {
            public int[] Indices; // zero-based, relative to the candidate pool
            public double[] Predicted;
            public double Error, Drift;
            public Evaluation Run;
        }

        // Linearize once at the full-data fit. Last three variables are the
        // predicted tool point, measured from the requested tool point.
        // Subtracting the rotation-induced motion of P keeps it fixed when
        // differentiating the other nine parameters.
        private static double[][] NormalBlocks(List<HandEyePoseRecord> poses, Mat k, Mat d,
            HandEyeResult full, double[] camera, double[] desiredTool)
        {
            double[] x = full.PixelParameters;
            int rows = poses[0].Corners.Length * 2;
            int n = rows * poses.Count;
            var j = new double[13][];
            for (int i = 0; i < 13; i++) j[i] = new double[n];
            double ignored;
            EvalResidual(CaseEyeInHand, poses, k,d,k,d, x, j[12], out ignored);
            int[] order = {0,1,2,6,7,8,9,10,11,3,4,5};
            var tool = new double[3];
            TransformPoint(full.R, full.T, camera, tool);
            for (int col = 0; col < 12; col++)
            {
                int v = order[col];
                double step = v % 6 < 3 ? 1e-6 : 1e-4;
                var tmp = new double[n];
                for (int sign = -1; sign <= 1; sign += 2)
                {
                    var y = (double[])x.Clone();
                    y[v] += step * sign;
                    if (v < 3)
                    {
                        var rot = new double[3,3];
                        RodriguesToR(new[] { y[0], y[1], y[2] }, rot);
                        var turned = new double[3];
                        MulMat3Vec(rot, camera, turned);
                        for (int a = 0; a < 3; a++) y[3+a] = tool[a] - turned[a];
                    }
                    EvalResidual(CaseEyeInHand, poses, k,d,k,d, y, tmp, out ignored);
                    for (int i = 0; i < n; i++) j[col][i] += sign * tmp[i] / (2*step);
                }
            }
            for (int a = 0; a < 3; a++)
                for (int i = 0; i < n; i++)
                    j[12][i] += j[9+a][i] * (desiredTool[a] - tool[a]);

            var h = new double[poses.Count][];
            for (int p = 0; p < poses.Count; p++)
            {
                h[p] = new double[156];
                for (int u = 0; u < 12; u++)
                    for (int v = u; v < 13; v++)
                    {
                        double sum = 0;
                        for (int i = p * rows; i < (p+1) * rows; i++) sum += j[u][i] * j[v][i];
                        h[p][13*u+v] = sum;
                    }
            }
            return h;
        }

        // Only the last three unknowns are needed. Work on the upper triangle
        // of the symmetric normal equations. Reject near-singular pivots.
        private static double Screen(double[] lo, double[] hi, double[] a)
        {
            for (int r = 0; r < 156; r += 13)
                for (int i = r + r/13; i < r+13; i++) a[i] = lo[i]+hi[i];
            for (int r = 0; r < 12; r++)
            {
                int b = 13*r;
                double pivot = a[b+r];
                if (!(pivot > 1e-12*(lo[b+r]+hi[b+r]))) return double.PositiveInfinity;
                double inv = 1 / pivot;
                for (int v = r+1; v < 12; v++)
                {
                    double f = a[b+v]*inv;
                    int row = 13*v;
                    for (int w = v; w < 13; w++) a[row+w] -= f*a[b+w];
                }
            }
            double z = -a[155]/a[154];
            double y = -(a[142]+a[141]*z)/a[140];
            double x = -(a[129]+a[128]*z+a[127]*y)/a[126];
            return x*x+y*y+z*z;
        }

        private static double[][] HalfSums(double[][] blocks, int start, int count, out int[] sizes)
        {
            var sums = new double[1 << count][];
            sizes = new int[sums.Length];
            sums[0] = new double[156];
            for (int i = 0; i < count; i++)
                for (int j = 0; j < (1 << i); j++)
                {
                    int m = j + (1 << i);
                    sizes[m] = sizes[j] + 1;
                    var dest = sums[m] = new double[156];
                    for (int a = 0; a < 156; a++) dest[a] = sums[j][a]+blocks[start+i][a];
                }
            return sums;
        }

        private sealed class Shortlist
        {
            private readonly List<Tuple<double,int>>[] bySize;
            private readonly int limit;
            public Shortlist(int n, int capacity)
            {
                limit = capacity;
                bySize = Enumerable.Range(0,n+1).Select(i => new List<Tuple<double,int>>()).ToArray();
            }
            public void Offer(int size, int mask, double score)
            {
                var list = bySize[size];
                if (!Finite(score) || (list.Count == limit && score > list[limit-1].Item1)) return;
                var item = Tuple.Create(score,mask);
                int i = list.BinarySearch(item);
                if (i >= 0 || ~i >= limit) return;
                list.Insert(~i,item);
                if (list.Count > limit) list.RemoveAt(limit);
            }
            public void Merge(Shortlist other)
            {
                for (int i = 0; i < bySize.Length; i++)
                    foreach (var item in other.bySize[i]) Offer(i,item.Item2,item.Item1);
            }
            public IEnumerable<int> Masks()
            {
                return bySize.SelectMany(list => list.Select(item => item.Item2));
            }
        }

        private static double Distance3(double[] a, double[] b)
        {
            double x=a[0]-b[0], y=a[1]-b[1], z=a[2]-b[2];
            return Math.Sqrt(x*x+y*y+z*z);
        }

        public static List<Selection> SelectByTarget(List<HandEyePoseRecord> poses, Mat k, Mat d,
            double[] camera, double[] end, double[] target, CancellationToken cancel, IProgress<string> progress)
        {
            cancel.ThrowIfCancellationRequested();
            int n = poses.Count;
            if (n < 5 || n > 26) throw new InvalidDataException("请勾选 5 至 26 组有效位姿。");
            if (camera.Length != 3 || end.Length != 6 || target.Length != 3 || camera[2] <= 0 ||
                !camera.Concat(end).Concat(target).All(Finite)) throw new InvalidDataException("验证点或位姿无效。");
            if (poses.Exists(p => p.CamIdx != 0 || p.Scene != CaseEyeInHand || p.Corners == null ||
                p.Corners.Length < 5 || string.IsNullOrEmpty(p.Frame) || p.Frame != poses[0].Frame))
                throw new InvalidDataException("请选择同一末端坐标系下有角点的左相机眼在手记录。");
            string issue = CheckPoses(CaseEyeInHand,poses);
            if (issue != null) throw new InvalidDataException(issue);
            var prepared = Prepare(poses,k,d);
            string report;
            var full = Fit(CaseEyeInHand,prepared,k,d,MethodAuto,Objective.Pixels,out report);
            var rot = new double[3,3];
            EulerToR(end[3],end[4],end[5],rot);
            var desired = new double[3];
            for (int a=0; a<3; a++)
                for (int b=0; b<3; b++) desired[a] += rot[b,a]*(target[b]-end[b]);
            Func<HandEyeResult,double[]> predict = fit => {
                double[] tool = new double[3], point = new double[3];
                TransformPoint(fit.R,fit.T,camera,tool);
                TransformPoint(rot,end,tool,point);
                return point;
            };
            var blocks = NormalBlocks(prepared,k,d,full,camera,desired);
            int split=n/2;
            int[] nl,nh;
            var lo = HalfSums(blocks,0,split,out nl);
            var hi = HalfSums(blocks,split,n-split,out nh);
            int workers = Math.Max(1,Math.Min(8,Environment.ProcessorCount-1));
            var opt = new ParallelOptions { MaxDegreeOfParallelism=workers, CancellationToken=cancel };
            int limit = n<=9 ? 512 : 16;
            var pool = new Shortlist(n,limit);
            int done=0;
            Action<string> status = s => { if (progress != null) progress.Report(s); };
            Parallel.For(0,workers,opt,worker => {
                var local = new Shortlist(n,limit);
                var a = new double[156];
                for (int i=worker; i<hi.Length; i+=workers)
                {
                    cancel.ThrowIfCancellationRequested();
                    for (int j=0; j<lo.Length; j++)
                    {
                        int count = nh[i]+nl[j];
                        if (count < 5) continue;
                        local.Offer(count,(i<<split)|j,n<=9 ? 0 : Screen(lo[j],hi[i],a));
                    }
                    int step = Interlocked.Increment(ref done);
                    if (step % Math.Max(1,hi.Length/100)==0)
                        status("组合初筛   "+(step*100/hi.Length)+"%");
                }
                lock (pool) pool.Merge(local);
            });
            var masks=pool.Masks().Concat(new[]{(1<<n)-1}).Distinct().ToArray();
            var fits=new Selection[masks.Length];
            done=0;
            Parallel.For(0,masks.Length,opt,i => {
                int[] ids=Enumerable.Range(0,n).Where(v => (masks[i] & (1<<v))!=0).ToArray();
                try
                {
                    string ignored;
                    var fit = Fit(CaseEyeInHand,ids.Select(v=>prepared[v]).ToList(),k,d,
                        MethodAuto,Objective.Pixels,out ignored);
                    var pred=predict(fit);
                    double err=Distance3(pred,target);
                    if (Finite(err)) fits[i]=new Selection {Indices=ids, Predicted=pred, Error=err};
                }
                catch (InvalidDataException) { } // invalid or degenerate subset
                int step=Interlocked.Increment(ref done);
                status("联合重投影精算   "+step+" / "+masks.Length);
            });
            var sorted = fits.Where(f=>f!=null).OrderBy(f=>f.Error).ToList();
            if (sorted.Count==0) throw new InvalidDataException("没有有效解，请检查姿态分布和标定参数。");
            // Keep the full set as a baseline and alternatives with more poses.
            var shortlist = sorted.Take(12).Concat(sorted.GroupBy(f=>f.Indices.Length)
                .Select(g=>g.First()).Where(f=>f.Indices.Length==n || f.Error<=sorted[0].Error+0.15))
                .Distinct().ToArray();
            done=0;
            Parallel.ForEach(shortlist,opt,f => {
                try
                {
                    var run=Evaluate(CaseEyeInHand,f.Indices.Select(v=>poses[v]).ToList(),k,d,
                        MethodAuto,Objective.Pixels,true,null);
                    if (run.Holdout.Count==f.Indices.Length)
                    {
                        f.Predicted=predict(run.Result);
                        f.Error=Distance3(f.Predicted,target);
                        f.Drift=run.LeaveOneOut.Max(r=>Distance3(predict(r),f.Predicted));
                        if (Finite(f.Error) && Finite(f.Drift) && Finite(run.Result.HoldoutRms))
                            f.Run=run;
                    }
                }
                catch (InvalidDataException) { }
                status("逐组留一复核   "+Interlocked.Increment(ref done)+" / "+shortlist.Length);
            });
            cancel.ThrowIfCancellationRequested();
            var verified=shortlist.Where(f=>f.Run!=null).OrderBy(f=>f.Error).ToList();
            if (verified.Count==0) throw new InvalidDataException("候选未通过完整留一验证，请检查位姿分布。");
            // Within 0.05 mm of the closest fit prefer lower sensitivity and holdout error.
            var best=verified.Where(f=>f.Error<=verified[0].Error+0.05)
                .OrderBy(f=>f.Error+0.05*(f.Drift+f.Run.Result.HoldoutRms))
                .ThenByDescending(f=>f.Indices.Length).First();
            verified.Remove(best);
            verified.Insert(0,best);
            return verified;
        }
    }
}
