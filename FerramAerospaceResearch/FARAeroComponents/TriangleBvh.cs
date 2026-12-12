using System;
using System.Collections.Generic;
using UnityEngine;

namespace FerramAerospaceResearch.FARAeroComponents
{
    /// <summary>
    /// Triangles in a bounding volume hierarchy, for "does this ray meet any of them" (PartHydrodynamics' enclosed and
    /// shadowed faces: a face's rays against its part's mesh and its neighbours'). Built by splitting the triangles'
    /// centroids at the middle of their longest axis, a leaf at a few triangles; a ray visits only the boxes it passes
    /// through, the nearest child first, and stops at its first hit.
    /// </summary>
    internal sealed class TriangleBvh
    {
        private const int LeafSize = 4;

        private readonly Vector3[] a, e1, e2;
        private readonly int[] order;   // triangle indices, each leaf's a run of them
        // the nodes: their boxes, and for an inner node its children (left, right), for a leaf its run (first, count);
        // as they are built
        private List<Vector3> min = new List<Vector3>(), max = new List<Vector3>();
        private List<int> left = new List<int>(), right = new List<int>(), first = new List<int>(), count = new List<int>();
        // ... and built, for the rays (in plain floats: Mono calls each Vector3 operator and indexer, and a List's):
        // a node's box 6 floats (its min, its max)
        private readonly float[] box;
        private readonly int[] nodeLeft, nodeRight, nodeFirst, nodeCount;

        /// <summary>The triangles (corner a, edges e1 and e2), indexed as given.</summary>
        public TriangleBvh(Vector3[] a, Vector3[] e1, Vector3[] e2)
        {
            this.a = a;
            this.e1 = e1;
            this.e2 = e2;
            int n = a.Length;
            order = new int[n];
            var centroid = new Vector3[n];
            for (int i = 0; i < n; i++)
            {
                order[i] = i;
                centroid[i] = a[i] + (e1[i] + e2[i]) / 3;
            }
            if (n > 0)
                Build(0, n, centroid);
            int nodes = min.Count;
            box = new float[6 * nodes];
            for (int i = 0; i < nodes; i++)
            {
                Vector3 lo = min[i], hi = max[i];
                box[6 * i] = lo.x;
                box[6 * i + 1] = lo.y;
                box[6 * i + 2] = lo.z;
                box[6 * i + 3] = hi.x;
                box[6 * i + 4] = hi.y;
                box[6 * i + 5] = hi.z;
            }
            nodeLeft = left.ToArray();
            nodeRight = right.ToArray();
            nodeFirst = first.ToArray();
            nodeCount = count.ToArray();
            min = max = null;
            left = right = first = count = null;
        }

        private int Build(int from, int to, Vector3[] centroid)
        {
            Vector3 lo = Vector3.positiveInfinity, hi = Vector3.negativeInfinity, clo = lo, chi = hi;
            for (int i = from; i < to; i++)
            {
                int t = order[i];
                Vector3 p0 = a[t], p1 = p0 + e1[t], p2 = p0 + e2[t];
                lo = Vector3.Min(lo, Vector3.Min(p0, Vector3.Min(p1, p2)));
                hi = Vector3.Max(hi, Vector3.Max(p0, Vector3.Max(p1, p2)));
                clo = Vector3.Min(clo, centroid[t]);
                chi = Vector3.Max(chi, centroid[t]);
            }
            int node = min.Count;
            min.Add(lo);
            max.Add(hi);
            left.Add(-1);
            right.Add(-1);
            first.Add(from);
            count.Add(to - from);
            if (to - from <= LeafSize)
                return node;
            Vector3 ext = chi - clo;
            int axis = ext.x >= ext.y && ext.x >= ext.z ? 0 : ext.y >= ext.z ? 1 : 2;
            float split = 0.5f * (clo[axis] + chi[axis]);
            int mid = from;
            for (int i = from; i < to; i++)
                if (centroid[order[i]][axis] < split)
                {
                    (order[i], order[mid]) = (order[mid], order[i]);
                    mid++;
                }
            if (mid == from || mid == to)
                mid = (from + to) / 2;   // (every centroid alike along it: halved as they are)
            int l = Build(from, mid, centroid), r = Build(mid, to, centroid);
            left[node] = l;
            right[node] = r;
            count[node] = 0;
            return node;
        }

        // the ray's entry into a box (its distance; +infinity: it misses it); the ray's origin and 1 / its direction
        private float Enter(int node, float ox, float oy, float oz, float ix, float iy, float iz)
        {
            float[] b = box;
            int at = 6 * node;
            float t0 = 0, t1 = float.PositiveInfinity;
            float lo = b[at], hi = b[at + 3];
            float ta = (lo - ox) * ix, tb = (hi - ox) * ix;
            if (float.IsNaN(ta) || float.IsNaN(tb))
            {
                // parallel to these faces: in the slab or not
                if (ox < lo || ox > hi)
                    return float.PositiveInfinity;
            }
            else
            {
                if (ta > tb)
                {
                    float s = ta;
                    ta = tb;
                    tb = s;
                }
                if (ta > t0)
                    t0 = ta;
                if (tb < t1)
                    t1 = tb;
                if (t0 > t1)
                    return float.PositiveInfinity;
            }
            lo = b[at + 1];
            hi = b[at + 4];
            ta = (lo - oy) * iy;
            tb = (hi - oy) * iy;
            if (float.IsNaN(ta) || float.IsNaN(tb))
            {
                if (oy < lo || oy > hi)
                    return float.PositiveInfinity;
            }
            else
            {
                if (ta > tb)
                {
                    float s = ta;
                    ta = tb;
                    tb = s;
                }
                if (ta > t0)
                    t0 = ta;
                if (tb < t1)
                    t1 = tb;
                if (t0 > t1)
                    return float.PositiveInfinity;
            }
            lo = b[at + 2];
            hi = b[at + 5];
            ta = (lo - oz) * iz;
            tb = (hi - oz) * iz;
            if (float.IsNaN(ta) || float.IsNaN(tb))
            {
                if (oz < lo || oz > hi)
                    return float.PositiveInfinity;
            }
            else
            {
                if (ta > tb)
                {
                    float s = ta;
                    ta = tb;
                    tb = s;
                }
                if (ta > t0)
                    t0 = ta;
                if (tb < t1)
                    t1 = tb;
                if (t0 > t1)
                    return float.PositiveInfinity;
            }
            return t0;
        }

        // (the nodes yet to visit; grown as a ray needs)
        private int[] stack = new int[64];

        /// <summary>
        /// Moller and Trumbore's: where the line from o along d meets the triangle (corner a, edges e1 and e2), t along
        /// d (false: it misses it, or runs along its plane).
        /// </summary>
        public static bool Ray(Vector3 o, Vector3 d, Vector3 a, Vector3 e1, Vector3 e2, out float t)
        {
            t = 0;
            Vector3 p = Vector3.Cross(d, e2);
            float det = Vector3.Dot(e1, p);
            if (Math.Abs(det) < 1e-12f)
                return false;
            float invDet = 1 / det;
            Vector3 s = o - a;
            float u = Vector3.Dot(s, p) * invDet;
            if (u < 0 || u > 1)
                return false;
            Vector3 q = Vector3.Cross(s, e1);
            float v = Vector3.Dot(d, q) * invDet;
            if (v < 0 || u + v > 1)
                return false;
            t = Vector3.Dot(e2, q) * invDet;
            return true;
        }

        // Ray on triangle j, in plain floats
        private bool Hit(int j, float ox, float oy, float oz, float dx, float dy, float dz, out float t)
        {
            t = 0;
            ref Vector3 f1 = ref e1[j];
            ref Vector3 f2 = ref e2[j];
            float e1x = f1.x, e1y = f1.y, e1z = f1.z, e2x = f2.x, e2y = f2.y, e2z = f2.z;
            float px = dy * e2z - dz * e2y, py = dz * e2x - dx * e2z, pz = dx * e2y - dy * e2x;
            float det = e1x * px + e1y * py + e1z * pz;
            if (Math.Abs(det) < 1e-12f)
                return false;
            float invDet = 1 / det;
            ref Vector3 c = ref a[j];
            float sx = ox - c.x, sy = oy - c.y, sz = oz - c.z;
            float u = (sx * px + sy * py + sz * pz) * invDet;
            if (u < 0 || u > 1)
                return false;
            float qx = sy * e1z - sz * e1y, qy = sz * e1x - sx * e1z, qz = sx * e1y - sy * e1x;
            float v = (dx * qx + dy * qy + dz * qz) * invDet;
            if (v < 0 || u + v > 1)
                return false;
            t = (e2x * qx + e2y * qy + e2z * qz) * invDet;
            return true;
        }

        /// <summary>
        /// How far along the ray from o along d the nearest triangle (not skip) beyond 0.1 mm is (d's length a unit;
        /// infinity: none). AnyHit(o, d, skip, tMax) is NearestHit(o, d, skip) &lt; tMax.
        /// </summary>
        public float NearestHit(Vector3 o, Vector3 d, int skip)
        {
            float best = float.PositiveInfinity;
            if (a.Length == 0)
                return best;
            float ox = o.x, oy = o.y, oz = o.z, dx = d.x, dy = d.y, dz = d.z, ix = 1 / dx, iy = 1 / dy, iz = 1 / dz;
            int[] st = stack;
            int sp = 0;
            if (Enter(0, ox, oy, oz, ix, iy, iz) < best)
                st[sp++] = 0;
            while (sp > 0)
            {
                int node = st[--sp];
                int n = nodeCount[node];
                if (n > 0)
                {
                    for (int i = nodeFirst[node], end = i + n; i < end; i++)
                    {
                        int j = order[i];
                        if (j != skip && Hit(j, ox, oy, oz, dx, dy, dz, out float t) && t > 1e-4f && t < best)
                            best = t;
                    }
                    continue;
                }
                int l = nodeLeft[node], r = nodeRight[node];
                float tl = Enter(l, ox, oy, oz, ix, iy, iz), tr = Enter(r, ox, oy, oz, ix, iy, iz);
                if (sp + 2 > st.Length)
                {
                    Array.Resize(ref stack, 2 * st.Length);
                    st = stack;
                }
                // the nearer one popped first; a box entered past the best hit holds nothing nearer
                if (tl <= tr)
                {
                    if (tr < best)
                        st[sp++] = r;
                    if (tl < best)
                        st[sp++] = l;
                }
                else
                {
                    if (tl < best)
                        st[sp++] = l;
                    if (tr < best)
                        st[sp++] = r;
                }
            }
            return best;
        }

        /// <summary>Whether the ray from o along d meets a triangle (not skip) beyond 0.1 mm (and within tMax, d's length a unit).</summary>
        public bool AnyHit(Vector3 o, Vector3 d, int skip, float tMax = float.PositiveInfinity)
        {
            if (a.Length == 0)
                return false;
            float ox = o.x, oy = o.y, oz = o.z, dx = d.x, dy = d.y, dz = d.z, ix = 1 / dx, iy = 1 / dy, iz = 1 / dz;
            int[] st = stack;
            int sp = 0;
            if (Enter(0, ox, oy, oz, ix, iy, iz) < float.PositiveInfinity)
                st[sp++] = 0;
            while (sp > 0)
            {
                int node = st[--sp];
                int n = nodeCount[node];
                if (n > 0)
                {
                    for (int i = nodeFirst[node], end = i + n; i < end; i++)
                    {
                        int j = order[i];
                        if (j != skip && Hit(j, ox, oy, oz, dx, dy, dz, out float t) && t > 1e-4f && t < tMax)
                            return true;
                    }
                    continue;
                }
                int l = nodeLeft[node], r = nodeRight[node];
                float tl = Enter(l, ox, oy, oz, ix, iy, iz), tr = Enter(r, ox, oy, oz, ix, iy, iz);
                if (tl > tMax)
                    tl = float.PositiveInfinity;
                if (tr > tMax)
                    tr = float.PositiveInfinity;
                if (sp + 2 > st.Length)
                {
                    Array.Resize(ref stack, 2 * st.Length);
                    st = stack;
                }
                // the nearer one popped first
                if (tl <= tr)
                {
                    if (tr < float.PositiveInfinity)
                        st[sp++] = r;
                    if (tl < float.PositiveInfinity)
                        st[sp++] = l;
                }
                else
                {
                    if (tl < float.PositiveInfinity)
                        st[sp++] = l;
                    st[sp++] = r;
                }
            }
            return false;
        }
    }
}
