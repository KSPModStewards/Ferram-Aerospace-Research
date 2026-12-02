using System;
using System.Collections;
using System.Collections.Generic;
using System.Reflection;
using KSP.UI.Screens;
using KspTest;
using UnityEngine;

namespace FerramAerospaceResearch.KspTests
{
    /// <summary>
    /// FAR's water model by hand: a toolbar button in flight (a blue circle with a wave) that puts the active vessel on
    /// the water as the water tests place their craft. Where it is, if it is over the sea; else at the tests' site (Kerbin:
    /// 0 N 60 W, east of KSC; RSS's Earth: off Cape Canaveral). Placed on rails at 600 m and back off them at rest, its nose
    /// level along its heading (a vessel built upright, from the VAB, stays upright), lowered until its lowest point
    /// touches the water, let down slowly while the water takes its weight until it floats still, then let go. The Set
    /// Position cheat's ease-in (its gravity cut to a tenth until the vessel lands, which on the water it never does) is
    /// turned off first: the hold does its job, at full gravity, so it settles at its true draft.
    /// In the test assembly, so it is in any install the tests have been deployed to; shown with FAR's debug tools
    /// (FARDebugValues.DebugTools, the debug options window's "Show Debug and Experimental Tools").
    /// </summary>
    [KSPAddon(KSPAddon.Startup.Flight, false)]
    public class FarWaterTools : MonoBehaviour
    {
        private ApplicationLauncherButton button;
        private bool busy;

        private void Start()
        {
            GameEvents.onGUIApplicationLauncherReady.Add(AddButton);
            FARDebugValues.DebugToolsChanged += OnDebugToolsChanged;
            if (ApplicationLauncher.Ready)
                AddButton();
        }

        private void OnDestroy()
        {
            GameEvents.onGUIApplicationLauncherReady.Remove(AddButton);
            FARDebugValues.DebugToolsChanged -= OnDebugToolsChanged;
            RemoveButton();
        }

        private void OnDebugToolsChanged()
        {
            if (FARDebugValues.DebugTools)
                AddButton();
            else
                RemoveButton();
        }

        private void RemoveButton()
        {
            if (button != null && ApplicationLauncher.Instance != null)
                ApplicationLauncher.Instance.RemoveModApplication(button);
            button = null;
        }

        private void AddButton()
        {
            if (button != null || ApplicationLauncher.Instance == null || !FARDebugValues.DebugTools)
                return;
            button = ApplicationLauncher.Instance.AddModApplication(Click, Click, null, null, null, null,
                                                                    ApplicationLauncher.AppScenes.FLIGHT, Icon());
        }

        private void Click()
        {
            button?.SetFalse(false);
            if (!busy)
                StartCoroutine(Run(Flatten(PutOnWater(Say))));
        }

        // runs it as a coroutine, its exceptions reported rather than left in the log
        private IEnumerator Run(IEnumerator e)
        {
            busy = true;
            while (true)
            {
                object current;
                try
                {
                    if (!e.MoveNext())
                        break;
                    current = e.Current;
                }
                catch (Exception x)
                {
                    Say("FAR test: could not put it on the water: " + x.Message);
                    Debug.LogException(x);
                    break;
                }
                yield return current;
            }
            busy = false;
        }

        private static void Say(string s)
        {
            ScreenMessages.PostScreenMessage(s, 6, ScreenMessageStyle.UPPER_CENTER);
            Debug.Log("[FAR test] " + s);
        }

        /// <summary>Nested enumerators (KspTest's waits) run in place, for Unity's coroutine.</summary>
        internal static IEnumerator Flatten(IEnumerator root)
        {
            var stack = new Stack<IEnumerator>();
            stack.Push(root);
            while (stack.Count > 0)
            {
                IEnumerator e = stack.Peek();
                if (!e.MoveNext())
                {
                    stack.Pop();
                    continue;
                }
                if (e.Current is IEnumerator inner)
                {
                    stack.Push(inner);
                    continue;
                }
                yield return e.Current;
            }
        }

        /// <summary>The water tests' site on a body: RSS's Earth off Cape Canaveral, else 0 N 60 W (Kerbin's sea).</summary>
        internal static (double lat, double lon) WaterSite(CelestialBody body) =>
            body.Radius > 1e6 ? (28.45, -80.45) : (0.0, -60.0);

        /// <summary>Puts the active vessel on the water (see the class); say reports what it did.</summary>
        internal static IEnumerator PutOnWater(Action<string> say)
        {
            Vessel v = FlightGlobals.ActiveVessel;
            if (v == null)
                yield break;
            CelestialBody body = v.mainBody;
            if (!body.ocean)
            {
                say($"FAR test: {body.bodyName} has no sea");
                yield break;
            }
            double lat = v.latitude, lon = v.longitude;
            bool here = v.altitude < 20000 && body.TerrainAltitude(lat, lon) < -5;
            if (!here)
                (lat, lon) = WaterSite(body);

            // its nose's heading (a vessel standing up, as the VAB builds them, keeps standing)
            Vector3 up = v.upAxis;
            Vector3 nose = v.ReferenceTransform != null ? v.ReferenceTransform.up : v.transform.up;
            bool upright = Mathf.Abs(Vector3.Dot(nose, up)) > 0.7f;
            Vector3 nh = Vector3.ProjectOnPlane(nose, up);
            double heading = upright || nh.sqrMagnitude < 1e-4f ? 90
                : Math.Atan2(Vector3.Dot(nh, (Vector3)v.east), Vector3.Dot(nh, (Vector3)v.north)) * 180 / Math.PI;

            EaseInOff(v);
            TimeWarp.SetRate(0, true);
            // (no g-force damage while it is moved: the jumps in its velocity the placement makes read as huge
            // accelerations, and parts of low g tolerance burst; VesselMover, which players place ships on the water
            // with, does the same every step it moves one)
            v.IgnoreGForces(240);
            yield return FarFlightProbe.Place(new FarFlightProbe.Condition
            {
                Name = "on the water", AltM = Math.Max(0, body.TerrainAltitude(lat, lon)) + 600, Lat = lat, Lon = lon, HeadingDeg = heading
            });
            v = FlightGlobals.ActiveVessel;
            up = v.upAxis;
            if (upright)
            {
                Transform rt = v.ReferenceTransform != null ? v.ReferenceTransform : v.transform;
                v.SetRotation(Quaternion.FromToRotation(rt.up, up) * v.transform.rotation);
            }
            Still(v, 0);
            yield return new WaitForFixedUpdate();

            // its lowest point (its colliders' own shapes, not their world-axis bounds: those reach metres below a long
            // hull lying across the world's axes) at the water
            double low = LowestAltitude(v, body);
            // (its height: its parts' origins' span above its lowest point)
            double high = low;
            foreach (Part p in v.parts)
                high = Math.Max(high, FlightGlobals.getAltitudeAtPos((Vector3d)p.transform.position, body));
            v.IgnoreGForces(240);
            if (low < double.MaxValue)
                v.SetPosition(v.vesselTransform.position - (Vector3d)up * low);
            Still(v, 0);

            // held while the water takes its weight: let down no faster than 0.5 m/s (0.15 of its height a second, a big
            // hull's: a ship's 4.4 m draft took 9 s at 0.5; at most 1 m/s, a tall ship's height no measure of its draft),
            // its drift and spin damped, the whole craft as one body (its parts' velocities its centre of mass's and its
            // spin's: each part held on its own pulled a big ship of many parts apart), until it floats still (or sinks
            // steadily, a sub with its ballast in), or has stopped going down (no new low for 1.5 s: a hull riding waves
            // bobs about its draft, never still; held to 20 s, its heave clamped and its roll damped all the while), or
            // 20 s (60 s while it is still going down: a deep draft let down at 1 m/s), then let go over 2 s
            double t0 = Planetarium.GetUniversalTime(), quiet = 0, lowest = double.MaxValue, sinceLow = 0;
            float maxDown = low < double.MaxValue ? Mathf.Clamp(0.15f * (float)(high - low), 0.5f, 1f) : 0.5f;
            while (true)
            {
                yield return new WaitForFixedUpdate();
                v = FlightGlobals.ActiveVessel;
                Hold(v, maxDown, 0.8f);
                double t = Planetarium.GetUniversalTime() - t0;
                PlaceLog(v, t, "held");
                quiet = v.Splashed && Math.Abs(v.verticalSpeed) < 0.15 ? quiet + TimeWarp.fixedDeltaTime : 0;
                if (v.altitude < lowest - 0.05)
                {
                    lowest = v.altitude;
                    sinceLow = 0;
                }
                else if (v.Splashed)
                    sinceLow += TimeWarp.fixedDeltaTime;
                if (t > 2 && (quiet > 1.5 || sinceLow > 1.5) || t > 20 && sinceLow > 0 || t > 60)
                    break;
            }
            double held = Planetarium.GetUniversalTime() - t0;
            // (let go over 2 s: the clamp on its heave widened and the damping eased off, not dropped at once)
            for (double tr = 0; tr < 2; tr += TimeWarp.fixedDeltaTime)
            {
                yield return new WaitForFixedUpdate();
                v = FlightGlobals.ActiveVessel;
                float k = (float)(tr / 2);
                Hold(v, maxDown + k * k * 20f, 0.8f + 0.2f * k);
                PlaceLog(v, held + tr, "letting go");
            }
            say($"FAR test: {v.vesselName} on the water at {lat:F2}, {lon:F2}{(here ? " (where it was)" : "")}, held {held:F1} s");
        }

        private static double placeLogNext;

        /// <summary>The cheats held while a test runs (KeepCheats): no crash damage and unbreakable joints both on or
        /// both off; null, as they are.</summary>
        internal static bool? HoldCheats;

        /// <summary>A test's cheats, put back as they were when disposed: none, a craft that holds together in stock
        /// holding together in FAR's water too; cheats=true, no crash damage and unbreakable joints (a test of a craft's
        /// drag, not its strength, or one that breaks in stock).</summary>
        internal static IDisposable TestCheats(TestContext ctx) => new Cheats(ctx.Param("cheats") == "true");

        private sealed class Cheats : IDisposable
        {
            private readonly bool crashWas = CheatOptions.NoCrashDamage, jointsWas = CheatOptions.UnbreakableJoints;
            private readonly bool? holdWas = HoldCheats;

            internal Cheats(bool on)
            {
                HoldCheats = on;
                KeepCheats(FlightGlobals.ActiveVessel);
            }

            public void Dispose()
            {
                HoldCheats = holdWas;
                CheatOptions.NoCrashDamage = crashWas;
                CheatOptions.UnbreakableJoints = jointsWas;
            }
        }

        /// <summary>The vessel's joints made unbreakable (the cheat's: an infinite break force).</summary>
        internal static int UnbreakableJoints(Vessel v)
        {
            int n = 0;
            if (v != null)
                foreach (Part p in v.parts)
                    if (p.attachJoint?.Joint != null && float.IsPositiveInfinity(p.attachJoint.Joint.breakForce))
                        n++;
            return n;
        }

        // the cheats held as the test wants them (HoldCheats), and the vessel's joints with them: PhysicsRangeExtender
        // (BDArmory's) turns both on while a vessel loads and puts back what it found, and a joint is unbreakable or not
        // as the cheat was when it was made (Part.ResetJoints, at an unpack), not as it is now (the cheats menu sets
        // each one too). Off: a 168-part ship's joints made under it held when they shouldn't; on, its joints made
        // without it broke at sea
        internal static void KeepCheats(Vessel v)
        {
            if (!(HoldCheats is bool on))
                return;
            bool flagged = CheatOptions.NoCrashDamage == on && CheatOptions.UnbreakableJoints == on;
            CheatOptions.NoCrashDamage = on;
            CheatOptions.UnbreakableJoints = on;
            if (v == null)
                return;
            // (its joints: reset when the flag was off what it is held at, or any of them isn't as it says)
            bool reset = !flagged;
            if (!reset)
                foreach (Part p in v.parts)
                {
                    ConfigurableJoint j = p.attachJoint?.Joint;
                    if (j != null && float.IsPositiveInfinity(j.breakForce) != on)
                    {
                        reset = true;
                        break;
                    }
                }
            if (reset)
                foreach (Part p in v.parts)
                    p.attachJoint?.SetUnbreakable(on, p.rigidAttachment);
        }

        // twice a second while it is put on the water: its altitude, speeds and parts, and the water's force on it (kN,
        // up) by kind, with the part taking the most
        internal static void PlaceLog(Vessel v, double t, string what)
        {
            if (t < placeLogNext - 1e-6 && t > 0.05)
                return;
            placeLogNext = t < 0.05 ? 0.5 : placeLogNext + 0.5;
            Vector3 up = v.upAxis;
            double all = 0, mom = 0, imp = 0, hs = 0, most = 0;
            string mostOn = "none";
            foreach (Part q in v.parts)
            {
                var hq = q.Modules.GetModule<FARAeroComponents.FARAeroPartModule>()?.Hydrodynamics;
                if (hq == null)
                    continue;
                Vector3 f = hq.LastForce + hq.LastHydrostaticForce;
                all += Vector3.Dot(f, up);
                mom += Vector3.Dot(hq.LastMomentumForce, up);
                imp += Vector3.Dot(hq.LastImpactForce, up);
                hs += Vector3.Dot(hq.LastHydrostaticForce, up);
                if (f.magnitude > most)
                {
                    most = f.magnitude;
                    mostOn = q.partInfo.name;
                }
            }
            double weight = v.GetTotalMass() * FlightGlobals.getGeeForceAtPosition(v.CoM).magnitude;
            Debug.Log($"[FAR test] placing {what} t {t:F1}: alt {v.altitude:F2} m, vertical {v.verticalSpeed:+0.00;-0.00} m/s, speed {v.srfSpeed:F2}, " +
                      $"{v.parts.Count} parts, weight {weight:F0} kN; water up {all:F0} (hydrostatic {hs:F0}, momentum {mom:F0}, impact {imp:F0}); " +
                      $"most on {mostOn} {most:F0} kN");
        }

        /// <summary>The altitude of the vessel's lowest collider point (its boxes', spheres', capsules' and meshes' own shapes).</summary>
        internal static double LowestAltitude(Vessel v, CelestialBody body)
        {
            double low = double.MaxValue;
            void At(Vector3 w) => low = Math.Min(low, FlightGlobals.getAltitudeAtPos((Vector3d)w, body));
            Vector3 down = -(Vector3)v.upAxis;
            foreach (Part p in v.parts)
                foreach (Collider c in p.GetComponentsInChildren<Collider>())
                {
                    if (!c.enabled || c.isTrigger)
                        continue;
                    Transform t = c.transform;
                    switch (c)
                    {
                        case BoxCollider b:
                            for (int i = 0; i < 8; i++)
                                At(t.TransformPoint(b.center + Vector3.Scale(b.size * 0.5f, new Vector3((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -1 : 1, (i & 4) == 0 ? -1 : 1))));
                            break;
                        case SphereCollider s:
                        {
                            Vector3 ls = t.lossyScale;
                            At(t.TransformPoint(s.center) + down * s.radius * Mathf.Max(Mathf.Abs(ls.x), Mathf.Abs(ls.y), Mathf.Abs(ls.z)));
                            break;
                        }
                        case CapsuleCollider k:
                        {
                            Vector3 ls = t.lossyScale;
                            float r = k.radius * Mathf.Max(Mathf.Abs(ls.x), Mathf.Abs(ls.y), Mathf.Abs(ls.z));
                            Vector3 axis = k.direction == 0 ? Vector3.right : k.direction == 1 ? Vector3.up : Vector3.forward;
                            float half = Mathf.Max(0, k.height * 0.5f - k.radius);
                            At(t.TransformPoint(k.center + axis * half) + down * r);
                            At(t.TransformPoint(k.center - axis * half) + down * r);
                            break;
                        }
                        case MeshCollider m when m.sharedMesh != null:
                            foreach (Vector3 vert in m.sharedMesh.vertices)
                                At(t.TransformPoint(vert));
                            break;
                        default:
                        {
                            Bounds b = c.bounds;
                            for (int i = 0; i < 8; i++)
                                At(b.center + Vector3.Scale(b.extents, new Vector3((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -1 : 1, (i & 4) == 0 ? -1 : 1)));
                            break;
                        }
                    }
                }
            return low;
        }

        // its fall held to maxDown m/s (no rise faster either), its drift and spin times keep each step: the whole
        // craft as one rigid body, its centre of mass's velocity and its spin (mass-weighted over its parts) held and
        // every part given what that makes at its place, so its joints aren't pulled
        private static void Hold(Vessel v, float maxDown, float keep)
        {
            v.IgnoreGForces(240);
            KeepCheats(v);
            Vector3 up = v.upAxis;
            double m = 0;
            // (its spin: its parts' own, mass-weighted: one rigid body's parts all turn at the same rate)
            Vector3 com = Vector3.zero, vel = Vector3.zero, w = Vector3.zero;
            foreach (Part p in v.parts)
                if (p.Rigidbody != null)
                {
                    float pm = p.Rigidbody.mass;
                    m += pm;
                    com += p.Rigidbody.worldCenterOfMass * pm;
                    vel += p.Rigidbody.velocity * pm;
                    w += p.Rigidbody.angularVelocity * pm;
                }
            if (m <= 0)
                return;
            com /= (float)m;
            vel /= (float)m;
            w /= (float)m;
            float vz = Vector3.Dot(vel, up);
            Vector3 vHeld = (vel - up * vz) * keep + up * Mathf.Clamp(vz, -maxDown, maxDown);
            Vector3 wHeld = w * keep;
            foreach (Part p in v.parts)
                if (p.Rigidbody != null)
                {
                    p.Rigidbody.velocity = vHeld + Vector3.Cross(wHeld, p.Rigidbody.worldCenterOfMass - com);
                    p.Rigidbody.angularVelocity = wHeld;
                }
        }

        // every part's velocity and spin times keep (0: stopped)
        private static void Still(Vessel v, float keep)
        {
            foreach (Part p in v.parts)
                if (p.Rigidbody != null)
                {
                    p.Rigidbody.velocity *= keep;
                    p.Rigidbody.angularVelocity *= keep;
                }
        }

        /// <summary>The Set Position cheat's ease-in off (FlightGlobals' own, as its "Disable ease-in" does).</summary>
        internal static void EaseInOff(Vessel v)
        {
            if (!v.easingInToSurface)
                return;
            typeof(FlightGlobals).GetMethod("ToggleVesselEaseIn", BindingFlags.NonPublic | BindingFlags.Instance)
                ?.Invoke(FlightGlobals.fetch, new object[] { v, false, 1.0 });
        }

        // a blue disc with a white wave
        private static Texture2D Icon()
        {
            const int n = 38;
            var tex = new Texture2D(n, n, TextureFormat.ARGB32, false);
            var clear = new Color(0, 0, 0, 0);
            var blue = new Color(0.15f, 0.45f, 0.85f, 1);
            for (int y = 0; y < n; y++)
                for (int x = 0; x < n; x++)
                {
                    float dx = x - n / 2f + 0.5f, dy = y - n / 2f + 0.5f;
                    bool disc = dx * dx + dy * dy <= 17 * 17;
                    float wave = n / 2f + 3 * Mathf.Sin(dx / 4f);
                    bool white = disc && Math.Abs(y - wave) < 1.6f && Math.Abs(dx) < 13;
                    tex.SetPixel(x, y, white ? Color.white : disc ? blue : clear);
                }
            tex.Apply();
            return tex;
        }
    }
}
