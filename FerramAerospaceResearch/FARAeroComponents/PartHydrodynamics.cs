using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using FerramAerospaceResearch.FARPartGeometry;
using UnityEngine;

namespace FerramAerospaceResearch.FARAeroComponents
{
    /// <summary>
    /// Water forces on a vessel's wet parts from their geometry, for the parts of them under the water plane, by strip
    /// (added-mass momentum) theory as used for planing hulls (Zarnick 1978). Each part clips its own mesh at the water
    /// (Gather); the parts that make one hull (wet bottoms in the same lane of water, touching along the flow: HullSolver)
    /// share one set of strips, so a hull built of several parts runs as the same hull in one part does:
    /// - the submerged surface is cut into strips across the horizontal flow; each strip's downward-facing area gives its
    ///   wetted beam w, bottom normal n and the velocity V of the bottom into the water (from the point velocity, so heave
    ///   and pitch rates count);
    /// - the water a strip passes takes up momentum m_a V, m_a = kA rho pi/2 (w/2)^2 per unit length; the hull feels
    ///   U d(m_a V)/ds (U the flow speed, s aft along the flow), pushing along -n: lift linear in trim, its drag share
    ///   (N sin tau), and damping of heave and pitch. Each strip's momentum change is spread aft over the rest of the
    ///   wetted run with the flat-plate loading sqrt((1-x)/x), so a chine-wetted plate's center of pressure is a quarter
    ///   of its wetted length behind the spray root (Savitsky's high-speed limit) instead of at it;
    /// - the flow leaves a bottom that falls away from it going aft (a step, a transom, a rising afterbody): a section
    ///   whose momentum m_a V is more than SeparationDrop below the run's peak (narrower, or its bottom less steep to the
    ///   flow) is in the separated, ventilated wake. It takes no momentum (the water keeps what it was given; no
    ///   suction) and no crossflow pull, and the run's pressure ends ahead of it. It planes again only where it meets
    ///   the water harder than the run ahead did. Once the flow ventilates the step, past the hump (from C_V
    ///   VentStartCv to VentFullCv), it carries no hydrostatic pressure either: it is in the hollow the bottom ahead
    ///   leaves, not under the level water;
    /// - crossflow drag 1/2 Cd rho w V|V| per strip (damping when U is small);
    /// - impact pressure 1/2 Cp rho vn^2 on steep faces moving into the water (a blunt bow);
    /// - entry: the momentum the water a hull newly wets takes up as it sinks into it (von Karman's water entry), as the
    ///   hull's added mass in heave grows, in so far as it is more than the crossflow drag gives that step (a flat face
    ///   meeting the water square on: all of it at once; a wedge or a ball: as it wets);
    /// - skin friction (ITTC-57) on the wetted area.
    /// A part whose mesh is closed takes its buoyancy from the water pressure on it; others keep stock's. A mesh's open
    /// edges (a B9 wing's pieces leave its root, tip and joins open) are capped for the pressure alone: the pressure on
    /// a closed surface in still water is straight up, on an open one it pushes through the gap. Faces where
    /// two parts meet inside the hull (a face whose outside lies in another wet part) are not wetted: they take no
    /// momentum, impact or friction, only their hydrostatic pressure, which the other part's face cancels.
    /// Foils (FAR wing parts: rudders, keels, dive planes, hydrofoils) are no part of a hull: FAR's wing model gives them
    /// their lift and drag in the water (its density on their wetted share), and they take only their buoyancy here.
    /// A section wholly under the water (a submarine's, or the ends of one awash) is no planing hull's: the water is on
    /// its top as on its bottom, and on its sides. The upward-facing faces make a mirrored set of strips (the same
    /// momentum, separation and crossflow, the flow pushing them down), and so do the faces looking to either side (the
    /// crossflow of a sideslip: their spans up and down, the flow pushing them sideways, in place of the impact pressure
    /// they take at the surface); the planing-only terms (the hydrostatic fade at speed, the ventilated step, impact on
    /// the top and sides) go: section by section, by how far under its top is, from the surface to SubmergedFade of the
    /// hull's deepest section below it. A symmetric body's two sides then cancel level (no lift from its thickness) and
    /// add up to the whole section's added mass at an angle, and a body of revolution yaws as it pitches. Under the water
    /// the flow does not leave the body as it leaves a planing bottom: each strip carries its own U d(m_a V) where it
    /// is (slender-body theory: no separated wake, no spreading aft), so a body of revolution feels Munk's couple, and
    /// where its section shrinks (the afterbody, its boundary layer thickening) only SubmergedRecovery of it comes
    /// back: the lift and the shortfall of the couple a real hull shows (DARPA SUBOFF's bare hull, Roddy 1990). The
    /// strips' loads push across the flow only (their share along it taken off as the section is under): the flow
    /// closes behind the body, and its thickness's pressures are no drag (d'Alembert); its drag is its friction. A
    /// section between the surface and SubmergedFade below it takes both, the planing's as it is at the surface.
    /// </summary>
    internal sealed partial class PartHydrodynamics
    {
        public static double AddedMassCoefficient = 1.0;
        public static double CrossflowDragIn = 1.0;
        public static double CrossflowDragOut = 0.5;
        public static double ImpactPressureCoefficient = 1.0;
        public static double EntryAddedMass = 1.0;   // the entry momentum's share (0: none)
        public static double StripLength = 0.25;
        public static double PlaningBuoyancy = 0.75;  // share of the hydrostatic force kept once planing (1: all of it)
        // the C_V (on the mean wetted beam) over which it fades to PlaningBuoyancy (from 1 to 3: TN 470's 11-A 0.3 in low
        // over its hump, with LowSpeedLiftFullCv 3)
        public static double PlaningBuoyancyStartCv = 1.5, PlaningBuoyancyFullCv = 3.5;
        // the planing run's load: each strip's momentum jump spread aft from its own station with the flat-plate loading
        // (0), or the run's whole jump spread so from its spray root (1; Savitsky's centre of pressure, three quarters of
        // the wetted length ahead of where the flow leaves, on a V bottom whose wetted width grows along the run), between
        public static double RunLoading = 1;
        public static double SeparationDrop = 0.1;    // a section's m_a V this share below the run's peak: flow separated
        // the wake behind a run (where the flow leaves a step or a transom) falls aft from the run's deepest point there at
        // this share of the run's keel slope: a bottom behind it reaching below that line is wetted again by the wake's
        // water (an afterbody at a trim past its own keel angle), and carries its pressure below the line
        public static double WakeSlope = 0.25;
        // under the water: the share of a shrinking section's momentum change the flow gives back (1: potential flow,
        // Munk's pure couple; 0: separated at the largest section, its lift and none of the couple aft of it). The body's
        // linear side force goes with 1 minus it: 0.75, DARPA SUBOFF's bare hull Y'v within 5% of Roddy's (N'v 1.08x;
        // 0.65: Y'v 1.34x, on a hull of its true volume), and with its stern fins Y'v, N'v, Y'r and N'r within 5%
        public static double SubmergedRecovery = 0.75;
        // under the water: crossflow drag coefficient of each side's strips on the flow across the body, either way (a
        // body's crossflow drag, Allen and Perkins: about 0.6 on its whole width, both sides). 0.45: DARPA SUBOFF's yaw
        // damping (N'r 0.9 of Roddy's, bare and with fins) with its side force at 18 deg drift within 25% (0.4: the
        // test submarine still turns away on its own; 0.5: the side force at large drift 35% high)
        public static double SubmergedCrossflowDrag = 0.45;
        // the step ventilates past the hump: on the hull's beam (its widest wetted strip, the chine's), from C_V 3 to 4.5.
        // NACA TN 716's float 57-B-5 free to trim then within 1.9 deg of its Fig. 4 (1.2 rms; from 2.5: 0.9 rms, but the
        // Cessna floatplane, heavier and its C.G. higher, sticks at its hump, its stern unsupported; from 2: the float too
        // runs away to 20-25 deg). Not on the mean wetted beam: that moves with the trim, and the afterbody's support with
        // it, which drove the floatplane on its step into porpoising as it pitched
        public static double VentStartCv = 3.0, VentFullCv = 4.5;
        // a section whose top is this share of the hull's deepest section's height below the water is wholly submerged
        // (no free surface)
        public static double SubmergedFade = 0.5;
        // below planing (the hull's beam Froude number C_V, on its widest strip): the planing (momentum) lift's share at
        // C_V 1 and below, all of it from LowSpeedLiftFullCv on (smoothly between); and the suction of the flow under a
        // hull not yet planing (its squat: TN 470's 11-A sinks below its rest draft to C_V ~2), LowSpeedSuction times
        // q times the planform pulling it down, fading out as the lift comes in (fitted to TN 470's Table II at 40 lb,
        // NacaHullTests: its 11-A rides 0.5 - 0.75 in too high below C_V 2.5 at every trim without them). Full at 3.5,
        // the planing buoyancy fading later with it: the hump's step draft within 0.1 in of TN 470's on average (at 3:
        // 0.3 in low, 7 deg C_V 2.49 0.65 in)
        public static double LowSpeedLift = 0.5, LowSpeedLiftFullCv = 3.5, LowSpeedSuction = 0.03;
        // the waves a hull not yet planing makes: a drag of WaveDrag times its displacement (the water its hydrostatics
        // hold up), from C_V 1 fading out as the planing lift comes in (LowSpeedLiftFullCv), as C_V^2 below 1 (TN 470's
        // 11-A at C_V 1 to 1.5 has about twice the resistance its planing terms give, at every trim)
        public static double WaveDrag = 0.045;
        // a displacement hull's resistance past its friction: Holtrop and Mennen's (1984) wave making (from the length
        // Froude number, the hull's fullness and its waterline's half angle of entrance), its immersed transom's and its
        // viscous form drag (1 + k1 on the friction), from the strips' own hull form at the waterline; in place of the
        // planing model's WaveDrag and its bows' steady impact pressure (a ship's bow pressure is given back along its
        // run, all but its waves: FAR's DTMB 5415 ran 6 - 15x its tank resistance on them). Blended with the planing
        // model on the lift coefficient planing would need, C_LB = 2 g vol / (U^2 B^2) (B the waterline's beam): the
        // displacement model alone from DisplacementCLb up, the planing model alone from PlaningCLb down, log-smooth
        // between. TN 470's 11-A runs from C_LB 0.43 (C_V 1) down, the Cessna's floats cross their hump at ~0.8 (Holtrop
        // there, at Fn ~0.65, far past its ships, held them on it); a destroyer at 33 kn is at 1.5, a cargo ship far above
        public static bool Displacement = true;
        public static double DisplacementCLb = 1.4, PlaningCLb = 0.9;
        // the waves a hull heaving, pitching or rolling at the surface makes, carrying its energy away (radiation
        // damping: what settles a ship within a few periods; the crossflow drag, V|V|, is next to none at small motions):
        // a pressure RadiationDamping rho sqrt(g B) times its bottom's vertical speed on its planform, B the strip's
        // wetted beam (a heaving strip's wave speed's scale; 0.25: a ship's heave about 0.2 of critical, its 1 m float's
        // much the same), fading with its section under the water as the strips' terms do; roll RadiationRollShare of
        // it (a ship's roll is lightly damped: its bilges radiate little)
        public static double RadiationDamping = 0.25, RadiationRollShare = 0.3;
        // ... and on a short, round hull its pitch and roll RadiationRoundShare of it alike: a body of revolution rocking
        // about its middle pushes little water up and down to make waves (Orion's drop tests rock for many seconds, ~0.07
        // of critical), where strips taken as 2D sections each radiate as if the water could not get round their ends.
        // Shares as above from a wetted length/beam of RadiationLongAspect up, the round share at 1, linear between
        public static double RadiationRoundShare = 0.1, RadiationLongAspect = 4;
        // the crossflow drag's share on a round hull (the same ramp to all of it at RadiationLongAspect): a 2D strip's Cd
        // has no ends; a disc's is ~0.6 of a 2D plate's (Hoerner, 1.17 to 1.98). Orion's pool drops rebound and rock more
        // than the strips' full crossflow lets a capsule
        public static double CrossflowRoundShare = 0.6;
        // ... and on a round hull it fades in with the strip's speed across the flow, as w^2 / (w^2 + w_t^2) with w_t this
        // C_V on its widest strip (sqrt(g bMax)): a small swing's flow stays on a round hull (low Keulegan-Carpenter) and
        // sheds little; a slam's separates. Orion's pool drop rocks on at ~0.8 of each swing
        public static double CrossflowTaperCv = 0.3;

        /// <summary>How long a wetted hull is for the 2D strips' damping: 0 for a round one (its wetted length no more
        /// than its widest strip), 1 from RadiationLongAspect up.</summary>
        internal static double LongRelief(double wettedLength, double bMax) =>
            bMax > 0 ? Math.Min(1, Math.Max(0, (wettedLength / bMax - 1) / (RadiationLongAspect - 1))) : 1;
        // ... fading out from a strip's beam Froude number C_V RadiationFadeCv to 2.5x it (moving, its strips'
        // momentum damps its heave and pitch: the waves it radiates are a slow hull's damping, not a planing one's)
        public static double RadiationFadeCv = 0.4;
        // a foil on a hull wholly under the water: the share (1: all of it) of the hull's upwash it feels as the hull
        // turns (FARWingAerodynamicModel.HullUpwash)
        public static double FoilHullUpwash = 1;
        // a part's mesh of at least MeshSimplifyMinTriangles simplified within MeshSimplifyTolerance of its shape (m; at
        // most MeshSimplifyShare of its smallest size: the 11-A model hull 1.1 mm, its beam 17 in, where 2.5 mm moved
        // its draft 1.5 mm; 0: never; MeshSimplifier): the water model's cost goes with the wet triangles (a float's
        // Spine collider of 6260: 13 ms a step on a floatplane in waves, 1.7 ms simplified), and a grid's clustering
        // to a count rounded off the step and chines (TN 470's 11-A 1.4 - 1.5x at 5 - 7 deg)
        public static double MeshSimplifyTolerance = 0.003, MeshSimplifyShare = 0.0025, MeshSimplifyMinTriangles = 500;
        // ... and a part under SmallPartShare of its vessel's size (its bounds' volume's cube root: a long thin shaft line
        // is small), within the larger of that and SmallPartVesselShare of the vessel's size, at most SmallPartOwnShare
        // of its own length and SmallPartThinShare of its smallest size (a thin plate keeps its thickness): its detail
        // is nothing to its hull's flow, and it costs as much as any (a 70 m ship's two propellers at 3 mm, 1224
        // triangles each against its hull's 404, were most of its polygons, its lee rays' targets and a 46 ms
        // closed-in rebuild each)
        public static double SmallPartShare = 0.05, SmallPartVesselShare = 0.002, SmallPartOwnShare = 0.01, SmallPartThinShare = 0.1;
        // a wet face's lee (whether the flow reaches it, a ray upstream) kept per (triangle, strip) and cast again each
        // LeeRefreshSteps steps (staggered), or at once when the flow's direction in its part turns more than LeeRefreshTurn
        // (cos): the rays graze the hull along its length, ~10 us each, 940 a step on a 70 m ship (9 ms)
        public const int LeeRefreshSteps = 10;
        public const float LeeRefreshTurn = 0.9986f;   // (3 deg)
        // a foil in the water hands its force to the first of its parents that is not a foil, whether or not that part is
        // in a hull (FARWingAerodynamicModel.WaterHost; false: only to a hull's part, as before: tests compare)
        public static bool FoilHostAnyBody = true;
        // a foil lying flat at the surface (a wing on the water, not a rudder or keel through it) is wet on its lower side
        // only: it planes, the water's share of its force this share of the two-sided foil's (a planing plate's lift,
        // pi tau, half a foil's 2 pi tau), and the water never pulls it down into itself (the suction on its lower side
        // ventilates from the surface). Fully under, a hydrofoil, both sides
        public static double PlaningFoilShare = 0.5;
        // a face is a strip's (the bottom's, the top's, a side's) as much as it looks that way (its area times its
        // normal's share in that direction), from this share on at the surface (the planing model's), from none under
        // the water (each section's sec between): there every face that looks that way at all is, so the strips do not
        // jump as a faceted section turns (a 12-sided collider rolled 15 deg moved a whole facet in or out of the
        // bottom's width)
        public static double FaceThreshold = 0.3;
        // the crush cap (g; 0: off): the load the water's dynamic forces (the hulls' and the wet foils'; not the
        // hydrostatics) put through a vessel's joints, held to this many g of its weight for a vessel of CrushRefMass
        // (t), scaled by (mass / CrushRefMass)^(2/3) (VesselHydrodynamics.Crush). Past it the airframe would fail: a
        // real one crushes and breaks up and the load falls, where KSP's parts hold any load whole (a 45 deg banked
        // ditch's wing digging in, then its nose, stopped an unbreakable airliner at 24-37 g)
        public static double CrushG = 0, CrushRefMass = 45;
        // a crushed airframe floods: the joint load the cap has taken off, per the vessel's mass (m/s), from
        // FloodStartDv to FloodFullDv, takes up to FloodMax of its parts' buoyancy, filling over FloodTau seconds (a
        // breached hull keeping all its buoyancy, driven deep while the cap held, shot back out of the water)
        public static double FloodMax = 0.5, FloodTau = 1.0, FloodStartDv = 2, FloodFullDv = 20;
        /// <summary>
        /// Stock's water drag and angular drag on the wet parts' rigidbodies (PartBuoyancy, FlightIntegrator), on top of
        /// this model's own damping: as stock applies them (Unity's rigidbody damping, which on a vessel of several parts
        /// puts a moment on it: it damps each part's share of the forces the joints pass on), as forces from each part's
        /// motion (Explicit: the same damping, none at rest), or none (the rigidbodies keep the air's angular drag; the
        /// default: stock's linear drag slowed a body plunging into the water well past what the water does, its depth
        /// after a drop short of SPH's; a floatplane porpoises without it, to be damped by the model itself).
        /// </summary>
        public enum WaterDampingMode { Stock, Explicit, None }
        public static WaterDampingMode WaterDamping = WaterDampingMode.None;
        // a mesh whose area-weighted normals sum to more than this share of its area is not closed: its hydrostatic
        // pressure would not add up to a buoyancy, and stock's stays
        public const double ClosureTolerance = 0.02;
        // nor one whose open edges take caps of more than this share of its area: a cap fanned across a large gap (a
        // missing face) need not follow the body
        public const double CapTolerance = 0.05;
        // ...unless its caps are flat (each loop within FlatCapFlatness of its size off its plane: an open hull's rim, a
        // shell's open end: the cap stands for the deck it lacks, nothing while the rim is out of the water) and close
        // it, its area vectors' sum after them under CappedResidual of its area (a loop walked only partly, a cap that
        // closes it roughly: on a small part sunk deep the pressure on the rest pushed it sideways), up to FlatCapShare
        public const double FlatCapShare = 0.75, FlatCapFlatness = 0.02, CappedResidual = 1e-3;
        public const int MinStrips = 4, MaxStrips = 40;
        // a face this far (m) out along its normal inside another part: the two parts meet there
        public const float ContactProbe = 0.005f;
        // a contact face with the other part's face against it, facing it, within this (m) along its normal: the two
        // faces meet and their pressures cancel. Any other contact face lies inside the other part, dry; a part all of
        // whose faces are dry is sealed inside others (a ballast in a hull, a tank in a fuselage) and takes no water
        // pressure. One only partly inside (a wing's root in a fuselage) keeps its pressure all round, the overlap
        // counted twice: each part's force its own volume's, straight up, not pushing on its joints
        public const float ContactTouch = 0.05f;

        // time spent (Stopwatch ticks) and work done since the counters were last reset (tests, benchmarks)
        public static long ProfileGatherTicks, ProfileSolveTicks, ProfileContactTicks, ProfileMeshTicks;
        public static long ProfileSteps, ProfileTrianglesTested, ProfilePolygons, ProfileContactPairs;
        public static long ProfileShadowBuilds, ProfileShadowTicks, ProfileShadowMaxTicks, ProfileLeeRays, ProfileLeeTicks,
            ProfilePieceTicks, ProfileImpactTicks;
        // DryFaces: its recomputes (the water's level or attitude moved), their time, the most in one step, the faces looked at,
        // and its rays: over each face's half (HemiDirs) and the open-surface tests' level rays
        public static long ProfileDryRuns, ProfileDryTicks, ProfileDryMaxTicks, ProfileDryFaces, ProfileDryHemiRays, ProfileDryOpenRays;
        // FAR's new meshes for a part found the same as before (EnsureMesh), nothing made again
        public static long ProfileMeshSame;
        public static void ResetProfile() =>
            ProfileGatherTicks = ProfileSolveTicks = ProfileContactTicks = ProfileMeshTicks =
                ProfileSteps = ProfileTrianglesTested = ProfilePolygons = ProfileContactPairs =
                    ProfileShadowBuilds = ProfileShadowTicks = ProfileShadowMaxTicks = ProfileLeeRays = ProfileLeeTicks =
                        ProfilePieceTicks = ProfileImpactTicks =
                            ProfileDryRuns = ProfileDryTicks = ProfileDryMaxTicks = ProfileDryFaces = ProfileDryHemiRays = ProfileDryOpenRays =
                                ProfileMeshSame = 0;

        internal readonly Part part;
        private List<GeometryMesh> meshSource;
        // FAR's pieces' places (each one's origin and its bounds' centre in part space: 2 per piece) and which were shown,
        // as the mesh was made of them: FAR keeps one list for a part and moves its pieces in it (a gear leg let down), so
        // a mesh made before it touched the water (Prewarm) was a gear's folded up, its wheels never in the water. Either
        // point moved MeshPoseMove or shown or hidden: made again. The centre catches a piece swung about its own origin
        // (a ramp or leg on its hinge); turned about its centre (an engine's fan) is no change
        private Vector3[] meshPoses;
        private bool[] meshShown;
        private const float MeshPoseMove = 0.05f;

        private static void MeshPoses(List<GeometryMesh> meshes, out Vector3[] poses, out bool[] shown)
        {
            poses = new Vector3[2 * meshes.Count];
            shown = new bool[meshes.Count];
            for (int i = 0; i < meshes.Count; i++)
            {
                GeometryMesh m = meshes[i];
                shown[i] = m != null && m.valid && m.gameObjectActiveInHierarchy && m.MeshLocalVerts != null;
                if (shown[i])
                {
                    poses[2 * i] = m.meshLocalToPart.GetColumn(3);
                    poses[2 * i + 1] = m.meshLocalToPart.MultiplyPoint3x4(m.meshLocalBounds.center);
                }
            }
        }

        private static bool PosesMoved(List<GeometryMesh> meshes, Vector3[] poses, bool[] shown)
        {
            if (poses == null || poses.Length != 2 * meshes.Count)
                return true;
            const float move2 = MeshPoseMove * MeshPoseMove;
            for (int i = 0; i < meshes.Count; i++)
            {
                GeometryMesh m = meshes[i];
                bool now = m != null && m.valid && m.gameObjectActiveInHierarchy && m.MeshLocalVerts != null;
                if (now != shown[i])
                    return true;
                if (now && (((Vector3)m.meshLocalToPart.GetColumn(3) - poses[2 * i]).sqrMagnitude > move2 ||
                            (m.meshLocalToPart.MultiplyPoint3x4(m.meshLocalBounds.center) - poses[2 * i + 1]).sqrMagnitude > move2))
                    return true;
            }
            return false;
        }

        // the part's mesh is these meshes' as they are
        private bool MeshesCurrent(List<GeometryMesh> meshes) => ReferenceEquals(meshes, meshSource) && !PosesMoved(meshes, meshPoses, meshShown);
        private int meshVersion;
        private Vector3[] localVerts = Array.Empty<Vector3>();
        private int[] tris = Array.Empty<int>();
        private int capStart;   // the triangles from this one on cap the mesh's open edges: pressure only, no wetted face
        private Bounds localBounds;
        // a closed mesh's leak: its area vectors' sum (part space; zero when it is truly closed), the cap it lacks
        private Vector3 leakArea;
        private Vector3[] worldVerts = Array.Empty<Vector3>();
        private float[] depths = Array.Empty<float>();

        // the triangles that meet another part, per other part (indices; null: none), those of them inside it with no
        // face of its against them (dry), and the stamps marking this step's union of each
        private readonly Dictionary<PartHydrodynamics, (int version, int otherVersion, int[] tris, int[] dry)> contacts =
            new Dictionary<PartHydrodynamics, (int, int, int[], int[])>();
        private int[] contactStamp = Array.Empty<int>(), dryStamp = Array.Empty<int>();
        private int stamp;

        // clipped submerged polygons (not contact faces): their vertices, counts, and source triangle normals
        internal readonly List<Vector3> PolyVerts = new List<Vector3>();
        internal readonly List<int> PolyCounts = new List<int>();
        internal readonly List<Vector3> PolyNormals = new List<Vector3>();
        internal readonly List<int> PolyTris = new List<int>();   // each polygon's triangle (its index in the mesh)
        // the lee cache: per (triangle, strip), the flow's direction (part space) it was cast for, the refresh period it
        // was cast in, and whether the face was in the lee then
        private readonly Dictionary<int, (Vector3 dir, int period, bool lee)> leeCache = new Dictionary<int, (Vector3, int, bool)>();
        private int gatherCount;
        private readonly List<Vector3> scratchA = new List<Vector3>(8);
        // each wet fan triangle's hydrostatic force and moment about the part's CoM, and its centroid
        internal readonly List<Vector3> HsForces = new List<Vector3>(), HsTorques = new List<Vector3>(), HsPoints = new List<Vector3>();
        internal double Gravity;
        internal Vector3 Origin;
        internal float OriginDepth;   // Origin's depth below the water (m)
        // a FAR wing part: a foil, FAR's wing model gives it its water forces (its buoyancy only here); a hull plate
        // (FARWingAerodynamicModel.hullPlate) is no foil, its water this model's as any hull part's
        private readonly ferram4.FARWingAerodynamicModel wingModel;
        internal bool Foil => wingModel != null && !wingModel.IsHullPlate;
        internal bool IsHullPlate => wingModel != null && wingModel.IsHullPlate;

        // the mesh is closed: its hydrostatic pressure is the part's buoyancy, which replaces stock's (part.buoyancy 0)
        // (and buoyancy from shape is on, FARDebugValues.shapeBuoyancy)
        public bool OwnsBuoyancy => meshCloses && FARDebugValues.shapeBuoyancy;
        private bool meshCloses;
        public double MeshVolume { get; private set; }
        public double OpenShare { get; private set; }   // the mesh's area vectors' sum over its area (0: closed), uncapped
        public double CapArea { get; private set; }     // the area of the caps on its open edges (m2)
        public int MeshTriangles => tris.Length / 3;
        internal float StockBuoyancy = -1;
        // stock's water drag and angular drag taken off the rigidbody for the hull to apply (WaterDampingMode.Explicit; -1: none)
        internal float DampDrag = -1, DampAngular;

        // what the last step did, for tests and display (kN, m2, m): this part's share of its hull's forces.
        // LastHydrostaticForce: the part's buoyancy when the mesh is closed, else the planing cut to stock's.
        // LastPlanform, LastWettedLength, LastLimiter, LastStrips: its hull's
        public Vector3 LastForce, LastMomentumForce, LastFrictionForce, LastImpactForce, LastCrossflowForce, LastHydrostaticForce, LastWaveForce,
                       LastRadiationForce;
        // the added mass in heave at the surface of the hull this part was in last step (kg), and when (water entry)
        internal double EntryMa, EntryTime = double.NaN;
        public Vector3 LastHydrostaticTorque;   // kN m, about the part's CoM (the closed mesh's pressure)
        public Vector3 LastTorque;              // kN m, LastForce's about the part's CoM
        public double LastWettedArea, LastPlanform, LastWettedLength, LastLimiter = 1;
        public int LastStrips;
        /// <summary>The hull this part was part of in the last step (null: dry).</summary>
        public HullResult Hull { get; internal set; }
        /// <summary>The hull this part was last part of, kept through the next step's start (Hull is cleared at it, and
        /// another part's FixedUpdate, a foil's, may run before or after the step's solve); null once it is dry.</summary>
        internal HullResult LastHull { get; set; }

        // every strip of the last step, bow first, when RecordStrips is set (tests): its position along the flow from the
        // wetted bow (m), wetted width (m), added mass per length (kg/m), normal velocity (m/s), momentum jump and the
        // load it carries (N), whether separated, and the load's point (world)
        public static bool RecordStrips;
        private static readonly List<(double x, double width, double ma, double v, double jump, double load, bool separated, Vector3 point)> NoStrips =
            new List<(double, double, double, double, double, double, bool, Vector3)>();
        public List<(double x, double width, double ma, double v, double jump, double load, bool separated, Vector3 point)> LastStripData =>
            Hull?.StripData ?? NoStrips;

        public PartHydrodynamics(Part part)
        {
            this.part = part;
            foreach (PartModule m in part.Modules)
                if (m is ferram4.FARWingAerodynamicModel w)
                    wingModel = w;
        }

        // FAR's meshes as last taken (part space, before simplifying), and whether these are the same (1 mm)
        private Vector3[] rawVerts;
        private int[] rawTris;
        private const float SameMeshTolerance = 1e-3f;

        private bool SameMesh(List<Vector3> verts, List<int> t)
        {
            if (rawVerts == null || rawVerts.Length != verts.Count || rawTris.Length != t.Count)
                return false;
            for (int i = 0; i < rawTris.Length; i++)
                if (rawTris[i] != t[i])
                    return false;
            for (int i = 0; i < rawVerts.Length; i++)
                if ((rawVerts[i] - verts[i]).sqrMagnitude > SameMeshTolerance * SameMeshTolerance)
                    return false;
            return true;
        }

        private bool EnsureMesh()
        {
            GeometryPartModule g = part.GetComponent<GeometryPartModule>();
            List<GeometryMesh> meshes = g != null ? g.meshDataList : null;
            if (meshes == null || meshes.Count == 0)
                return false;
            if (MeshesCurrent(meshes))
                return tris.Length > 0;

            long t0 = Stopwatch.GetTimestamp();
            // made ahead for these meshes (Prewarm): its result, waited for if a worker has it now, made here if none
            // has started it
            MeshBuild b = TakeMeshJob(meshes);
            if (b == null)
            {
                MeshCapture c = CaptureMesh(meshes);
                // FAR hands over new meshes (a voxel update, an animation's state) as often as not with nothing moved:
                // the same faces where they were keep everything made of them (the closed-in faces, the dry ones and
                // the neighbours', the BVHs), which took a cargo ramp, its bay and an engine ~0.4 s to make again
                if (SameMesh(c.Verts, c.Tris))
                {
                    meshSource = meshes;
                    meshPoses = c.Poses;
                    meshShown = c.Shown;
                    ProfileMeshSame++;
                    ProfileMeshTicks += Stopwatch.GetTimestamp() - t0;
                    return tris.Length > 0;
                }
                b = BuildMesh(c, false);
            }
            InstallMesh(b);
            ProfileMeshTicks += Stopwatch.GetTimestamp() - t0;
            return tris.Length > 0;
        }

        // a part's FAR meshes as taken on the main thread (in part space), for BuildMesh (on any thread)
        private sealed class MeshCapture
        {
            public List<GeometryMesh> Source;
            public Vector3[] Poses;
            public bool[] Shown;
            public readonly List<Vector3> Verts = new List<Vector3>();
            public readonly List<int> Tris = new List<int>();
            public readonly System.Text.StringBuilder Log = new System.Text.StringBuilder();
            public int Pieces;
            public double VesselSize;
        }

        // what BuildMesh made of them, for InstallMesh (on the main thread)
        private sealed class MeshBuild
        {
            public List<GeometryMesh> Source;
            public Vector3[] Poses;
            public bool[] Shown;
            public Vector3[] RawVerts, Verts;
            public int[] RawTris, Tris;
            public int CapStart;
            public double CapArea, Volume, OpenShare;
            public Bounds Bounds;
            public bool Closes;
            public Vector3 Leak;
            public string Log;
            // made ahead too (Prewarm): its own BVH and its dry candidates with their rays' reaches (null: not)
            public TriangleBvh Bvh;
            public sbyte[] DryState;
            public float[] DryReach;
            public bool DryNone;
            public long Ticks;
        }

        private MeshCapture CaptureMesh(List<GeometryMesh> meshes)
        {
            var c = new MeshCapture { Source = meshes };
            MeshPoses(meshes, out c.Poses, out c.Shown);
            void Sink(string name, Vector3[] mv, int[] mt, Matrix4x4 toPart)
            {
                c.Log.Append($" {name}({mt.Length / 3})");
                AddMesh(mv, mt, toPart, c.Verts, c.Tris);
                c.Pieces++;
            }
            FarMeshes(meshes, Sink, c.Log);
            c.VesselSize = VesselSize();
            return c;
        }

        // the part's mesh from its FAR meshes: simplified, its open edges capped, faces closing a hollow in dropped, its
        // volume and whether it closes; dry: its own BVH and dry candidates too. No Unity objects: any thread
        private static MeshBuild BuildMesh(MeshCapture c, bool dry)
        {
            long t0 = Stopwatch.GetTimestamp();
            List<Vector3> verts = c.Verts;
            List<int> t = c.Tris;
            System.Text.StringBuilder log = c.Log;
            var b = new MeshBuild { Source = c.Source, Poses = c.Poses, Shown = c.Shown, RawVerts = verts.ToArray(), RawTris = t.ToArray() };
            int unsimplified = t.Count / 3;
            if (MeshSimplifyTolerance > 0 && unsimplified >= MeshSimplifyMinTriangles && verts.Count > 0)
            {
                var b0 = new Bounds(verts[0], Vector3.zero);
                foreach (Vector3 w in verts)
                    b0.Encapsulate(w);
                double smallest = Math.Min(b0.size.x, Math.Min(b0.size.y, b0.size.z));
                double tol = Math.Min(MeshSimplifyTolerance, MeshSimplifyShare * smallest);
                double largest = Math.Max(b0.size.x, Math.Max(b0.size.y, b0.size.z)), vesselSize = c.VesselSize;
                double bulk = Math.Pow(Math.Max(b0.size.x, 1e-3) * Math.Max(b0.size.y, 1e-3) * Math.Max(b0.size.z, 1e-3), 1 / 3.0);
                if (bulk < SmallPartShare * vesselSize)
                    tol = Math.Max(tol, Math.Min(Math.Min(SmallPartVesselShare * vesselSize, SmallPartOwnShare * largest),
                                                 SmallPartThinShare * smallest));
                if (MeshSimplifier.Simplify(verts, t, tol) > 0)
                    log.Append($"; simplified from {unsimplified} within {tol * 1000:F1} mm (size {largest:F2} m, bulk {bulk:F2} m, vessel {vesselSize:F1} m)");
            }

            // closed and outward: the area vectors cancel and the enclosed volume (capped) is positive
            Vector3 openSum = Vector3.zero;
            double area = 0;
            for (int i = 0; i + 2 < t.Count; i += 3)
            {
                Vector3 n2 = Vector3.Cross(verts[t[i + 1]] - verts[t[i]], verts[t[i + 2]] - verts[t[i]]);   // twice the area, outward
                openSum += n2 * 0.5f;
                area += n2.magnitude * 0.5;
            }
            int capStart = t.Count / 3;
            b.CapArea = CapOpenEdges(verts, t, out int loops, out double roughCap);
            if (loops > 0)
                log.Append($"; {loops} open edge loops capped, {b.CapArea:F4} m2 ({roughCap:F4} not flat)");
            // (pieces together sealing a space in: their faces on it dropped, when that closes a hollow in, its volume
            // grown; pieces only overlapping, a B9 wing's, are left as they are: their buried faces' pressures cancel,
            // and dropping them left its skin's seams a little open)
            if (c.Pieces > 1)
            {
                double before = SignedVolume(verts, t);
                var trial = new List<int>(t);
                int trialCap = capStart;
                int dropped = DropEnclosed(verts, trial, ref trialCap);
                double after = dropped > 0 ? SignedVolume(verts, trial) : before;
                if (dropped > 0 && after > 1.05 * before)
                {
                    t.Clear();
                    t.AddRange(trial);
                    capStart = trialCap;
                    log.Append($"; {dropped} faces closing a hollow in dropped ({before:F3} to {after:F3} m3)");
                }
            }
            Vector3 areaSum = Vector3.zero;
            double volume = 0;
            for (int i = 0; i + 2 < t.Count; i += 3)
            {
                Vector3 a = verts[t[i]], bb = verts[t[i + 1]], cc = verts[t[i + 2]];
                areaSum += Vector3.Cross(bb - a, cc - a) * 0.5f;
                volume += Vector3.Dot(a, Vector3.Cross(bb, cc)) / 6.0;
            }
            b.Volume = volume;
            var bounds = new Bounds(verts.Count > 0 ? verts[0] : Vector3.zero, Vector3.zero);
            foreach (Vector3 w in verts)
                bounds.Encapsulate(w);
            b.Bounds = bounds;
            log.Append($"; part-space bounds {bounds.min:F3} to {bounds.max:F3}");
            b.Closes = area > 0 && volume > 0 &&
                       (openSum.magnitude < ClosureTolerance * area && b.CapArea < CapTolerance * area ||
                        loops > 0 && roughCap <= 0 && b.CapArea < FlatCapShare * area && areaSum.magnitude < CappedResidual * area);
            b.Leak = areaSum;
            b.OpenShare = area > 0 ? openSum.magnitude / area : 1;
            b.CapStart = capStart;
            b.Verts = verts.ToArray();
            b.Tris = t.ToArray();
            b.Log = log.ToString();
            // (an open mesh never owns its buoyancy, so never has dry faces worked out: none made for it)
            if (dry && b.Closes && b.Tris.Length > 0)
            {
                b.Bvh = MeshBvh(b.Verts, b.Tris);
                FindDryCandidates(b.Bvh, b.Verts, b.Tris, out b.DryState, out b.DryReach);
                b.DryNone = Array.IndexOf(b.DryState, (sbyte)1) < 0;
            }
            b.Ticks = Stopwatch.GetTimestamp() - t0;
            return b;
        }

        // BuildMesh's mesh as the part's (on the main thread): everything made of the old one made again as it is
        // next needed, but what came made with it
        private void InstallMesh(MeshBuild b)
        {
            rawVerts = b.RawVerts;
            rawTris = b.RawTris;
            capStart = b.CapStart;
            CapArea = b.CapArea;
            MeshVolume = b.Volume;
            localBounds = b.Bounds;
            meshCloses = b.Closes;
            leakArea = b.Leak;
            OpenShare = b.OpenShare;
            if (!OwnsBuoyancy)
                RestoreStockBuoyancy();
            FARLogger.Info($"Hydrodynamics of {part.partInfo?.name}: {b.Tris.Length / 3} triangles from FAR's meshes{b.Log}; " +
                           $"volume {b.Volume:F3} m3, open {OpenShare:F4} of its area: " +
                           (meshCloses ? "buoyancy from its pressure" : "stock buoyancy") +
                           (FARDebugValues.shapeBuoyancy ? "" : " (buoyancy from shape off: stock's)"));
            localVerts = b.Verts;
            tris = b.Tris;
            worldVerts = new Vector3[localVerts.Length];
            depths = new float[localVerts.Length];
            contactStamp = new int[tris.Length / 3];
            dryStamp = new int[tris.Length / 3];
            contacts.Clear();
            meshSource = b.Source;
            meshPoses = b.Poses;
            meshShown = b.Shown;
            meshVersion++;
            if (b.DryState != null && !IsHullPlate)
            {
                // its dry candidates found (DryFaces' new mesh, its first recompute to come)
                int n = tris.Length / 3;
                bool keep = dryState != null && dryState.Length == n && (haveSimplex || haveLevel);
                ownBvh = b.Bvh;
                ownBvhVersion = meshVersion;
                dryCandidateKey = -1 - meshVersion;
                dryState = b.DryState;
                dryReach = b.DryReach;
                dryNone = b.DryNone;
                dryJob = false;
                dryCorners.Clear();
                if (!keep)
                {
                    haveSimplex = haveLevel = false;
                }
                simplexKey = levelKey = long.MinValue;
                dryKey = keep ? long.MinValue + 1 : long.MinValue;
            }
        }

        // the vessel's size (m): the span of its parts' origins, and the largest part's own bounds (0 with no vessel)
        // (kept per vessel till its parts change: every part's renderers walked, for each part's mesh)
        private static readonly Dictionary<Vessel, (int version, double size)> vesselSizes = new Dictionary<Vessel, (int, double)>();

        private double VesselSize()
        {
            Vessel v = part.vessel;
            if (v == null || v.parts.Count == 0)
                return 0;
            HookStructure();
            if (vesselSizes.TryGetValue(v, out var known) && known.version == structureVersion)
                return known.size;
            if (vesselSizes.Count > 32)
                vesselSizes.Clear();
            double size = MeasureVessel(v);
            vesselSizes[v] = (structureVersion, size);
            return size;
        }

        private double MeasureVessel(Vessel v)
        {
            Transform root = v.rootPart != null ? v.rootPart.partTransform : part.partTransform;
            var b = new Bounds(root.InverseTransformPoint(v.parts[0].partTransform.position), Vector3.zero);
            float own = 0;
            foreach (Part q in v.parts)
            {
                b.Encapsulate(root.InverseTransformPoint(q.partTransform.position));
                foreach (Renderer r in q.GetComponentsInChildren<Renderer>(false))
                    own = Math.Max(own, r.bounds.size.magnitude);
            }
            return Math.Max(b.size.magnitude, own);
        }

        /// <summary>
        /// The meshes the water model reads for a part, FAR's (what its voxels are made from: colliders or visible
        /// meshes, by FAR's own choice per part), piece by piece: each one's name, its vertices and triangles, and its
        /// transform into part space (what the model joins into the part's mesh).
        /// </summary>
        private static void FarMeshes(List<GeometryMesh> meshes, Action<string, Vector3[], int[], Matrix4x4> sink, System.Text.StringBuilder log)
        {
            var seen = new List<(int verts, int tris, Bounds bounds, Vector3 area)>();
            foreach (GeometryMesh m in meshes)
            {
                if (m == null || !m.valid || !m.gameObjectActiveInHierarchy || m.MeshLocalVerts == null)
                    continue;
                Matrix4x4 toPart = m.meshLocalToPart;
                // the same mesh twice (a copy for another purpose, LODs) would count its surface twice: the same counts,
                // bounds and area facing each way (a B9 wing's surface, its top and bottom, and its section, its root and
                // tip, share the first three: the same 8 corners)
                Bounds pb = GeometryMesh.TransformBounds(m.meshLocalBounds, toPart);
                Vector3 area = FacingArea(m.MeshLocalVerts, m.triangles, toPart);
                bool copy = seen.Exists(s => s.verts == m.MeshLocalVerts.Length && s.tris == m.triangles.Length &&
                                             (s.bounds.center - pb.center).sqrMagnitude < 1e-6f &&
                                             (s.bounds.size - pb.size).sqrMagnitude < 1e-6f &&
                                             (s.area - area).sqrMagnitude < 1e-6f * Math.Max(1, area.sqrMagnitude));
                if (copy)
                {
                    log.Append($" {m.meshTransform.name}(copy skipped)");
                    continue;
                }
                seen.Add((m.MeshLocalVerts.Length, m.triangles.Length, pb, area));
                sink(m.meshTransform.name, m.MeshLocalVerts, m.triangles, toPart);
            }
        }

        // a mesh's area facing along each axis of the part, either way (m2)
        private static Vector3 FacingArea(Vector3[] mv, int[] mt, Matrix4x4 toPart)
        {
            Vector3 sum = Vector3.zero;
            for (int i = 0; i + 2 < mt.Length; i += 3)
            {
                Vector3 a = toPart.MultiplyPoint3x4(mv[mt[i]]);
                Vector3 n = Vector3.Cross(toPart.MultiplyPoint3x4(mv[mt[i + 1]]) - a, toPart.MultiplyPoint3x4(mv[mt[i + 2]]) - a);
                sum += new Vector3(Math.Abs(n.x), Math.Abs(n.y), Math.Abs(n.z)) * 0.5f;
            }
            return sum;
        }

        // vertices this close (m, part space) are one where the mesh's pieces meet
        private const float WeldTolerance = 1e-4f;

        // Shadowed's last result and what it was computed from (this mesh's version and its neighbours'), and its
        // triangles (this part's and its neighbours', in this part's space) for Lee
        private bool[] shadowed;
        private long shadowKey = -1;
        private TriangleBvh shadowBvh;
        // the neighbours' places in this part's space it was computed at (its triangles were put there), and their
        // designed places (orgPos / orgRot: a hinge, a servo moves those; a joint's flex does not)
        private readonly List<Matrix4x4> shadowPoses = new List<Matrix4x4>(8), shadowOrgPoses = new List<Matrix4x4>(8);
        // its neighbours two joints out (their modules: a neighbour's hydrodynamics comes once it is wet), found again
        // when a vessel's parts change (structureVersion)
        private readonly List<FARAeroPartModule> nearModules = new List<FARAeroPartModule>(16);
        private readonly List<PartHydrodynamics> nb = new List<PartHydrodynamics>(8);
        private int nearVersion = -1;
        private Vessel nearVessel;
        private static int structureVersion;
        private static bool structureHooked;

        private static void HookStructure()
        {
            if (structureHooked)
                return;
            structureHooked = true;
            GameEvents.onVesselWasModified.Add(v => structureVersion++);
        }
        // a neighbour's designed place (orgPos / orgRot, relative to this part's) moved this far (m) or turned this far
        // (its axes' change, ~10 deg): computed again, at most once in PoseEvery s (a hinge's, a servo's travel). Not
        // its place now: a joint's flex is no change of shape, and a 70 m ship's hull, keel and rudder flex 0.3 m
        // against its propellers under way, 1.1 m in waves (a 13 ms rebuild 1.4 times a second; a big boat's keel foils
        // every step, 17 ms each, once took the frame rate)
        private const float PoseMove = 0.2f, PoseTurn = 0.17f, PoseEvery = 1f;
        private float shadowBuiltAt = float.NegativeInfinity;
        private int shadowLogged = -1;

        private void FindNear()
        {
            HookStructure();
            if (nearVersion == structureVersion && ReferenceEquals(nearVessel, part.vessel))
                return;
            nearVersion = structureVersion;
            nearVessel = part.vessel;
            nearModules.Clear();
            var near = new HashSet<Part> { part };
            var ring = new List<Part> { part };
            for (int hop = 0; hop < 2; hop++)
            {
                var next = new List<Part>();
                foreach (Part p in ring)
                {
                    foreach (Part q in p.children)
                        if (q != null && near.Add(q))
                            next.Add(q);
                    if (p.parent != null && near.Add(p.parent))
                        next.Add(p.parent);
                }
                ring = next;
            }
            foreach (Part q in near)
                if (q != part && q.Modules.GetModule<FARAeroPartModule>() is FARAeroPartModule m)
                    nearModules.Add(m);
        }

        private string poseWhy = "";
        // a part's designed place in this part's space (from the vessel's orgPos / orgRot, which flex leaves alone)
        private Matrix4x4 OrgPose(Part q) =>
            Matrix4x4.TRS(part.orgPos, part.orgRot, Vector3.one).inverse * Matrix4x4.TRS(q.orgPos, q.orgRot, Vector3.one);
        private bool PosesMoved()
        {
            if (shadowOrgPoses.Count != nb.Count)
            {
                poseWhy = "neighbours changed";
                return true;
            }
            for (int i = 0; i < nb.Count; i++)
            {
                Matrix4x4 now = OrgPose(nb[i].part), was = shadowOrgPoses[i];
                float moved = (now.GetColumn(3) - was.GetColumn(3)).magnitude;
                if (moved > PoseMove)
                {
                    poseWhy = $"{nb[i].part.partInfo?.name} moved {moved:F2} m";
                    return true;
                }
                for (int c = 0; c < 3; c++)
                {
                    Vector4 a = now.GetColumn(c), b = was.GetColumn(c);
                    if ((a - b).sqrMagnitude > PoseTurn * PoseTurn * b.sqrMagnitude)
                    {
                        poseWhy = $"{nb[i].part.partInfo?.name} turned {Mathf.Sqrt((a - b).sqrMagnitude / Mathf.Max(b.sqrMagnitude, 1e-12f)) * Mathf.Rad2Deg:F1} deg";
                        return true;
                    }
                }
            }
            return false;
        }

        /// <summary>
        /// Whether a face's point (world, just off it) is in the lee of this part's or its neighbours' bodies along a
        /// direction (world: upstream, the way the face moves through the water): a ray from it that way meets them.
        /// Kept per (triangle, strip) (LeeRefreshSteps, LeeRefreshTurn); cast reports whether a ray went out.
        /// </summary>
        internal bool LeeCached(int tri, int strip, Vector3 point, Vector3 dir, out bool cast)
        {
            cast = false;
            if (shadowBvh == null)
                return false;
            Transform tf = part.partTransform;
            Vector3 d = tf.InverseTransformDirection(dir).normalized;
            int key = tri * 64 + strip;
            // (each entry's period offset by its key: the casts spread over the steps, not all in one)
            int period = (gatherCount + (key & 0x7fffffff) % LeeRefreshSteps) / LeeRefreshSteps;
            if (leeCache.TryGetValue(key, out var e) && e.period == period && Vector3.Dot(e.dir, d) > LeeRefreshTurn)
                return e.lee;
            cast = true;
            bool lee = shadowBvh.AnyHit(tf.InverseTransformPoint(point), d, -1);
            leeCache[key] = (d, period, lee);
            return lee;
        }

        // --- faces the sea doesn't reach: the air a hull holds (an open boat's hollow, a skin of plates' inside) ---

        // the faces of this part's mesh no sea water reaches past the meshes around it (DryFaces): not one ray from the
        // face over the half it looks into gets to the open sea. A ray that leaves level or downward and meets nothing is
        // in it; one that rises and meets nothing short of the surface came up through open water if the surface there
        // is open (a level ray from it meets nothing) and through the hull's own opening if not (every level ray from it
        // meets the hull's walls). An open boat's inner wall and floor (the hollow walled round, open above the water)
        // are dry, and a decked hull's inside; a submarine's top stays wet, its rays rising to an open surface. Once the
        // rim goes under, the surface over the hollow is open and it floods. Neither pressure nor flow on a dry face.
        // The meshes: the part's own (an open boat as one closed mesh, its deck caved in), and for a hull plate
        // (FARWingAerodynamicModel.hullPlate) the vessel's (VesselMeshes: the plates and the deck together). Faces a ray
        // over their half meets the meshes at all are the only ones that can be dry (candidates, found once a mesh as
        // the recomputes come to them): a convex part has none. The rest depends on the water's level and the hull's
        // attitude: computed again when the level moves DryLevelStep or the attitude DryTurn. With the candidates,
        // each one's rays over its half (HemiDirs from its middle) are cast once, to how far each goes (dryReach;
        // infinity: it meets nothing), so a new level or attitude only compares those with the surface; and in one
        // recompute, the surface's openness is looked at once in each OpenCell of it (the rays of many faces come up
        // within a few centimetres).
        // A face's dryness fades with the level and the attitude, without a jump: the level and the up's three parts
        // over a grid (DryLevelStep; the up's DryTurnStep, the part's farthest point moved no more than a level step by
        // it), the dry faces found at the corners of the simplex of it the level and attitude are in (Kuhn's: 5 of its
        // cell's 16), and each step a face is the share of dry its place in the simplex gives (DryWeights). Simplices side
        // by side share the corners of their common side, so the dryness goes on without a jump from one to the next,
        // a recompute's few steps too (the place weighed by the simplex it had, its weights held at 0 and up: at its
        // side, the next one's own); a corner found is kept (dryCorners), crossing into a simplex mostly finding one new
        // one. Dry or wet at once, a recess's rim at the water (a gear well, a cockpit's) flooded and drained as it
        // rocked, a jump in its buoyancy each time, not the same at the same place and attitude, and kept a floating
        // wreck rocking for good (0.2 rad/s, 0.04 m/s heave); corners a whole DryTurn tilted (a 4 deg cell's) put a long
        // open hull's rim under at an end, and the blend of them flooded it.
        private readonly Dictionary<long, bool[]> dryCorners = new Dictionary<long, bool[]>();   // NoneDry: none dry
        private static readonly bool[] NoneDry = new bool[0];
        private const int DryCornersKept = 512;
        // the simplex in use: its corners' grid places (level, up x, y, z), their dry faces, the order its edges go in
        private readonly int[,] simplexAt = new int[5, 4];
        private readonly bool[][] simplexDry = new bool[5][];
        private readonly int[] simplexOrder = new int[4];
        private long simplexKey = long.MinValue;
        private bool haveSimplex;
        private float dryTurnStep = DryTurn;
        private long turnStepVersion = long.MinValue;
        private float[] dryWeights;
        private const long LevelLoCorner = long.MinValue + 1, LevelHiCorner = long.MinValue + 2;
        // at speed (AttitudeBlur): the dry faces at the bottom and the top of the level's step, at the attitude its
        // recompute had (that step and the attitude's DryTurn bin its key)
        private bool[] levelLo = NoneDry, levelHi = NoneDry;
        private int levelBase;
        private long levelKey = long.MinValue;
        private bool haveLevel;
        private sbyte[] dryState;   // a face: 0 not looked at yet this mesh, 1 a candidate, -1 not one
        private bool dryNone;       // every face looked at, none a candidate
        private float[] dryReach;   // [face * HemiDirs.Length + ray], the candidates' (others unset)
        private const float OpenCell = 0.1f;

        // a recompute under way (dryJob): for jobKey's simplex, its corners not yet found, the faces from jobNext on still to do
        private sealed class DryCorner
        {
            public long Key;
            public float Level;
            public Vector3 Up;
            public bool[] Result;
            public int Count;
            public readonly Dictionary<long, bool> Memo = new Dictionary<long, bool>();
        }

        private bool dryJob;
        private long jobKey;
        private readonly int[,] jobAt = new int[5, 4];
        private readonly int[] jobOrder = new int[4];
        private bool jobWantsSimplex, jobWantsLevel;
        private long jobLevelKey;
        private int jobLevelBase;
        private readonly List<DryCorner> jobCorners = new List<DryCorner>();
        private readonly List<DryCorner> cornerPool = new List<DryCorner>();
        private int jobNext, jobCandidates;
        private long jobTicks;
        // the work a step a recompute does (a mesh's own first one all at once): DryWork, a face looked at or a ray cast
        // a unit. A cargo ramp's ~490 candidates and ~1600 rays took 15-90 ms in one step, several times a second as a
        // boat ran through waves
        private const int DryWorkPerStep = 300;
        private static long dryWork;
        // debug: compute every recompute the old way too (no cached reaches, no openness memo), counting the faces the two
        // disagree on (ProfileDryMismatches)
        public static bool DryCheck;
        public static long ProfileDryMismatches;
        private long dryKey = long.MinValue, dryCandidateKey = long.MinValue;
        private int dryLoggedMin = -1, dryLoggedMax = -1;
        private TriangleBvh ownBvh;
        private int ownBvhVersion = -1;
        private const float DryLevelStep = 0.05f, DryTurn = 0.05f, DryTurnMin = 0.004f;
        // how far the up's grid step moves a part's farthest point (m): the waterline's blur at its ends (0.05 left the
        // cockpit end heaving 0.015 m/s for good, 0.1 still slow; a whole 4 deg flooded the 11-A shell)
        public static double DryTurnReach = 0.15;

        private TriangleBvh OwnBvh()
        {
            if (ownBvh != null && ownBvhVersion == meshVersion)
                return ownBvh;
            ownBvh = MeshBvh(localVerts, tris);
            ownBvhVersion = meshVersion;
            return ownBvh;
        }

        // a mesh's triangles in a BVH, a face's index its triangle's (any thread; one thread at a time casting in it)
        private static TriangleBvh MeshBvh(Vector3[] v, int[] t)
        {
            int n = t.Length / 3;
            var ta = new Vector3[n];
            var te1 = new Vector3[n];
            var te2 = new Vector3[n];
            for (int i = 0; i < n; i++)
            {
                Vector3 a = v[t[3 * i]];
                ta[i] = a;
                te1[i] = v[t[3 * i + 1]] - a;
                te2[i] = v[t[3 * i + 2]] - a;
            }
            return new TriangleBvh(ta, te1, te2);
        }

        // a face (corner a, edges e1 and e2; self, its index in bvh) looked at the first time: whether a ray over its
        // half meets the meshes (a candidate: it can be dry), and then its rays' reaches (reach[f * HemiDirs.Length + k])
        private static bool Candidate(TriangleBvh bvh, Vector3 a, Vector3 e1, Vector3 e2, int self, float[] reach, int f)
        {
            if (!Blocked(bvh, a, e1, e2, self))
                return false;
            int hn = HemiDirs.Length;
            FaceFrame(a, e1, e2, out Vector3 o, out Vector3 nn, out Vector3 b1, out Vector3 b2);
            for (int k = 0; k < hn; k++)
            {
                Vector3 hd = HemiDirs[k];
                reach[f * hn + k] = bvh.NearestHit(o, b1 * hd.x + b2 * hd.y + nn * hd.z, self);
            }
            return true;
        }

        // every face of a part's own mesh looked at (DryFaces' dryState, dryReach): any thread
        private static void FindDryCandidates(TriangleBvh bvh, Vector3[] v, int[] t, out sbyte[] state, out float[] reach)
        {
            int n = t.Length / 3;
            state = new sbyte[n];
            reach = null;
            for (int f = 0; f < n; f++)
            {
                Vector3 a = v[t[3 * f]], e1 = v[t[3 * f + 1]] - a, e2 = v[t[3 * f + 2]] - a;
                reach ??= new float[n * HemiDirs.Length];
                state[f] = Candidate(bvh, a, e1, e2, f, reach, f) ? (sbyte)1 : (sbyte)-1;
            }
        }

        private static long CornerKey(int level, int x, int y, int z) =>
            ((level + 500000L) << 30) | ((long)(x + 512) << 20) | ((long)(y + 512) << 10) | (long)(z + 512);

        // the up's grid step for this mesh: its farthest point (from the origin the level is taken at) moved no more than
        // DryTurnReach by it (a hull plate's: across its vessel), within DryTurnMin and DryTurn
        private float DryTurnStep(long version)
        {
            if (turnStepVersion == version)
                return dryTurnStep;
            turnStepVersion = version;
            double r = 0;
            if (IsHullPlate)
                r = 0.5 * VesselSize();
            else
                for (int k = 0; k < 8; k++)
                {
                    Vector3 c = new Vector3((k & 1) != 0 ? localBounds.max.x : localBounds.min.x, (k & 2) != 0 ? localBounds.max.y : localBounds.min.y,
                                            (k & 4) != 0 ? localBounds.max.z : localBounds.min.z);
                    r = Math.Max(r, c.magnitude);
                }
            dryTurnStep = (float)Math.Max(DryTurnMin, Math.Min(DryTurn, DryTurnReach / Math.Max(r, 1e-3)));
            return dryTurnStep;
        }

        // the simplex the grid place g (level, up x, y, z in grid steps) is in: its corners (at) and its edges' order
        private static void Simplex(float[] g, int[,] at, int[] order)
        {
            var f = new float[4];
            for (int d = 0; d < 4; d++)
            {
                int b = Mathf.FloorToInt(g[d]);
                at[0, d] = b;
                f[d] = g[d] - b;
                order[d] = d;
            }
            // (its parts largest first)
            for (int i = 1; i < 4; i++)
                for (int j = i; j > 0 && f[order[j]] > f[order[j - 1]]; j--)
                    (order[j], order[j - 1]) = (order[j - 1], order[j]);
            for (int k = 0; k < 4; k++)
                for (int d = 0; d < 4; d++)
                    at[k + 1, d] = at[k, d] + (order[k] == d ? 1 : 0);
        }

        private static long SimplexKey(int[,] at, int[] order) =>
            CornerKey(at[0, 0], at[0, 1], at[0, 2], at[0, 3]) * 24 + order[0] * 6 + order[1] * 2 + (order[2] > order[3] ? 1 : 0);

        private float[] GridPlace(float level, Vector3 up, float turn) =>
            new[] { level / DryLevelStep, up.x / turn, up.y / turn, up.z / turn };

        // the attitude's blur's share (DryWeights): all of it at rest, none at speed. Its hydrostatics must store and give
        // back what they take for a hull to come to rest; at speed the flow's forces are what matter, and a few degrees'
        // blur left a ditching airliner's engine ducts and wheel wells dry at attitudes it wasn't at: it slewed round
        // and tore its engines off (14 g). From DryBlurFullSpeed to DryBlurNoneSpeed (m/s over the surface) it fades out
        public static double DryBlurFullSpeed = 1, DryBlurNoneSpeed = 3;

        private float AttitudeBlur()
        {
            double s = part.vessel != null ? part.vessel.srfSpeed : 0;
            double x = Math.Max(0, Math.Min(1, (s - DryBlurFullSpeed) / Math.Max(1e-3, DryBlurNoneSpeed - DryBlurFullSpeed)));
            return (float)(1 - x * x * (3 - 2 * x));
        }

        /// <summary>
        /// Each face's dryness this step, 0 (wet) to 1 (null: none dry), for the water's up (world) and this part's
        /// origin's depth.
        /// </summary>
        private float[] DryFaces(Vector3 upWorld, double depth0)
        {
            TriangleBvh bvh;
            Matrix4x4 toBvh;
            int baseIndex;
            long version;
            if (IsHullPlate)
            {
                VesselMeshes vm = VesselMeshes.For(part.vessel);
                if (vm == null || !vm.BaseOf(this, out baseIndex, out toBvh))
                    return null;
                bvh = vm.Bvh;
                version = vm.Version * 1000003L + meshVersion;
            }
            else
            {
                if (tris.Length == 0)
                    return null;
                bvh = OwnBvh();
                toBvh = Matrix4x4.identity;
                baseIndex = 0;
                version = -1 - meshVersion;
            }
            int n = tris.Length / 3;
            long t0 = Stopwatch.GetTimestamp();
            if (dryCandidateKey != version)
            {
                // a new mesh: its candidates found as the recomputes come to its faces. Its first recompute is done at
                // once, unless the faces are as many as before (an animation's travel, an engine's fan turned: the
                // same faces moved), whose dryness is kept till it's done
                dryCandidateKey = version;
                bool keep = dryState != null && dryState.Length == n && (haveSimplex || haveLevel);
                dryState = new sbyte[n];
                dryReach = null;
                dryNone = false;
                dryJob = false;
                dryCorners.Clear();
                if (!keep)
                {
                    haveSimplex = haveLevel = false;
                }
                simplexKey = levelKey = long.MinValue;
                dryKey = keep ? long.MinValue + 1 : long.MinValue;
            }
            if (dryNone)
                return null;
            // the water's up and level in the meshes' space (a point on the surface: the origin's depth above it)
            Vector3 upPart = part.partTransform.InverseTransformDirection(upWorld).normalized;
            Vector3 up = toBvh.MultiplyVector(upPart).normalized;
            float level = Vector3.Dot(toBvh.MultiplyPoint3x4(upPart * (float)depth0), up);
            float turn = DryTurnStep(version);
            float[] g = GridPlace(level, up, turn);
            float blur = AttitudeBlur();
            if (!dryJob)
            {
                // the simplex (blur > 0) and the level's step at the attitude as it is (blur < 1) it needs, found already?
                var at = new int[5, 4];
                var order = new int[4];
                long sKey = long.MinValue, lKey = long.MinValue;
                int il = Mathf.FloorToInt(level / DryLevelStep);
                if (blur > 0)
                {
                    Simplex(g, at, order);
                    sKey = version * 31 + SimplexKey(at, order);
                }
                if (blur < 1)
                    lKey = version * 31 + il * 1000003L + Mathf.RoundToInt(up.x / DryTurn) * 961 + Mathf.RoundToInt(up.y / DryTurn) * 31 +
                           Mathf.RoundToInt(up.z / DryTurn);
                bool wantSimplex = blur > 0 && sKey != simplexKey, wantLevel = blur < 1 && lKey != levelKey;
                if (!wantSimplex && !wantLevel)
                    return DryWeights(g, level, blur, n);
                // its corners not yet found, DryWorkPerStep a step, the faces as they were till it's done (a new
                // mesh's first at once)
                foreach (DryCorner c in jobCorners)
                    cornerPool.Add(c);
                jobCorners.Clear();
                jobWantsSimplex = wantSimplex;
                jobWantsLevel = wantLevel;
                if (wantSimplex)
                {
                    for (int k = 0; k < 5; k++)
                    {
                        long ck = CornerKey(at[k, 0], at[k, 1], at[k, 2], at[k, 3]);
                        if (dryCorners.ContainsKey(ck))
                            continue;
                        Vector3 cu = new Vector3(at[k, 1], at[k, 2], at[k, 3]) * turn;
                        jobCorners.Add(NewCorner(ck, at[k, 0] * DryLevelStep, cu.sqrMagnitude < 1e-6f ? up : cu.normalized));
                    }
                    Array.Copy(at, jobAt, at.Length);
                    Array.Copy(order, jobOrder, 4);
                    jobKey = sKey;
                }
                if (wantLevel)
                {
                    jobCorners.Add(NewCorner(LevelLoCorner, il * DryLevelStep, up));
                    jobCorners.Add(NewCorner(LevelHiCorner, (il + 1) * DryLevelStep, up));
                    jobLevelKey = lKey;
                    jobLevelBase = il;
                }
                if (jobCorners.Count == 0)
                {
                    // the simplex's corners all found before (a boat rocking back): used as they are. (Every face has
                    // been looked at by then: a corner kept is a recompute of this mesh done)
                    UseSimplex(at, order, sKey);
                    return DryWeights(g, level, blur, n);
                }
                dryJob = true;
                jobNext = 0;
                jobCandidates = 0;
                jobTicks = 0;
            }
            bool all = dryKey == long.MinValue;
            long budget = all ? long.MaxValue : DryWorkPerStep, work0 = dryWork;
            int hn = HemiDirs.Length;
            int f = jobNext;
            for (; f < n && dryWork - work0 < budget; f++)
            {
                if (dryState[f] < 0)
                    continue;
                Face(toBvh, f, out Vector3 a, out Vector3 e1, out Vector3 e2);
                if (dryState[f] == 0)
                {
                    // first look at this face: a candidate if a ray over its half meets the meshes, its rays' reaches
                    dryWork += hn;
                    dryReach ??= new float[n * hn];
                    dryState[f] = Candidate(bvh, a, e1, e2, baseIndex + f, dryReach, f) ? (sbyte)1 : (sbyte)-1;
                    if (dryState[f] < 0)
                        continue;
                }
                jobCandidates++;
                ProfileDryFaces++;
                // (past the part's own mesh, only a face in a hollow open to the air: a ray of its up to the surface
                // clear. One every ray of which meets the mesh is buried in it (a B9 panel's pieces overlap, an
                // engine's casing): its pressure is its part's own, cancelled by the face it lies against)
                for (int k = 0; k < jobCorners.Count; k++)
                {
                    DryCorner c = jobCorners[k];
                    dryWork++;
                    bool dry = !SeaReaches(bvh, a, e1, e2, baseIndex + f, c.Up, c.Level, out bool surfaced, dryReach, f, c.Memo) && (IsHullPlate || surfaced);
                    if (DryCheck)
                    {
                        bool was = !SeaReaches(bvh, a, e1, e2, baseIndex + f, c.Up, c.Level, out bool s0, null, f, null) && (IsHullPlate || s0);
                        if (was != dry)
                            ProfileDryMismatches++;
                    }
                    if (!dry)
                        continue;
                    c.Result ??= new bool[n];
                    c.Result[f] = true;
                    c.Count++;
                }
            }
            jobNext = f;
            long dt = Stopwatch.GetTimestamp() - t0;
            jobTicks += dt;
            ProfileDryTicks += dt;
            if (!all)   // (a step's slice; not a new mesh's first recompute, all at once)
                ProfileDryMaxTicks = Math.Max(ProfileDryMaxTicks, dt);
            if (jobNext < n)
                return DryWeights(g, level, blur, n);
            dryJob = false;
            dryKey = 0;
            dryNone = jobCandidates == 0;
            ProfileDryRuns++;
            if (dryCorners.Count + jobCorners.Count > DryCornersKept)
            {
                // (all but the simplex in use's and this one's)
                var kept = new List<KeyValuePair<long, bool[]>>();
                for (int k = 0; k < 5; k++)
                {
                    long ck = CornerKey(simplexAt[k, 0], simplexAt[k, 1], simplexAt[k, 2], simplexAt[k, 3]);
                    if (haveSimplex && dryCorners.TryGetValue(ck, out bool[] r))
                        kept.Add(new KeyValuePair<long, bool[]>(ck, r));
                    ck = CornerKey(jobAt[k, 0], jobAt[k, 1], jobAt[k, 2], jobAt[k, 3]);
                    if (jobWantsSimplex && dryCorners.TryGetValue(ck, out r))
                        kept.Add(new KeyValuePair<long, bool[]>(ck, r));
                }
                dryCorners.Clear();
                foreach (var kv in kept)
                    dryCorners[kv.Key] = kv.Value;
            }
            int min = int.MaxValue, max = 0;
            foreach (DryCorner c in jobCorners)
            {
                if (c.Key == LevelLoCorner)
                    levelLo = c.Result ?? NoneDry;
                else if (c.Key == LevelHiCorner)
                    levelHi = c.Result ?? NoneDry;
                else
                    dryCorners[c.Key] = c.Result ?? NoneDry;
                min = Math.Min(min, c.Count);
                max = Math.Max(max, c.Count);
            }
            double ms = jobTicks * 1000.0 / Stopwatch.Frequency;
            if (min != dryLoggedMin || max != dryLoggedMax || ms > 20)
                FARLogger.Info($"Hydrodynamics of {part.partInfo?.name}: {min} to {max} of {n} faces out of the sea's reach " +
                               $"({jobCorners.Count} corners, {ms:F0} ms)");
            dryLoggedMin = min;
            dryLoggedMax = max;
            if (jobWantsSimplex)
                UseSimplex(jobAt, jobOrder, jobKey);
            if (jobWantsLevel)
            {
                levelBase = jobLevelBase;
                levelKey = jobLevelKey;
                haveLevel = true;
            }
            return DryWeights(g, level, blur, n);
        }

        // a corner to find (from the pool)
        private DryCorner NewCorner(long key, float level, Vector3 up)
        {
            DryCorner c;
            if (cornerPool.Count > 0)
            {
                c = cornerPool[cornerPool.Count - 1];
                cornerPool.RemoveAt(cornerPool.Count - 1);
            }
            else
                c = new DryCorner();
            c.Key = key;
            c.Level = level;
            c.Up = up;
            c.Result = null;
            c.Count = 0;
            c.Memo.Clear();
            return c;
        }

        private void UseSimplex(int[,] at, int[] order, long key)
        {
            Array.Copy(at, simplexAt, at.Length);
            Array.Copy(order, simplexOrder, 4);
            for (int k = 0; k < 5; k++)
                if (!dryCorners.TryGetValue(CornerKey(at[k, 0], at[k, 1], at[k, 2], at[k, 3]), out simplexDry[k]))
                    simplexDry[k] = NoneDry;
            simplexKey = key;
            haveSimplex = true;
        }

        // each face's dryness at grid place g: blur of it the simplex in use's corners', weighed by g's place in it (held
        // at 0 and up, a place past it as its next recompute runs at its side, the next simplex's own), the rest the
        // level's step's at its attitude as it was (levelLo, levelHi: the level's place in the step, held to it); the
        // one found already all of it till the other is
        private float[] DryWeights(float[] g, float level, float blur, int n)
        {
            if (!haveSimplex)
                blur = 0;
            if (!haveLevel)
                blur = haveSimplex ? 1 : 0;
            bool any = false;
            if (blur > 0)
                for (int k = 0; k < 5; k++)
                    any |= simplexDry[k].Length > 0;
            if (blur < 1 && haveLevel)
                any |= levelLo.Length > 0 || levelHi.Length > 0;
            if (!any)
                return null;
            var w = new float[5];
            if (blur > 0)
            {
                var f = new float[4];
                for (int d = 0; d < 4; d++)
                    f[d] = g[d] - simplexAt[0, d];
                w[0] = 1 - f[simplexOrder[0]];
                for (int k = 1; k < 4; k++)
                    w[k] = f[simplexOrder[k - 1]] - f[simplexOrder[k]];
                w[4] = f[simplexOrder[3]];
                float sum = 0;
                for (int k = 0; k < 5; k++)
                {
                    w[k] = Math.Max(0, w[k]);
                    sum += w[k];
                }
                if (sum <= 1e-6f)
                {
                    w[0] = 1;
                    sum = 1;
                }
                for (int k = 0; k < 5; k++)
                    w[k] *= blur / sum;
            }
            float x = haveLevel ? Mathf.Clamp01(level / DryLevelStep - levelBase) : 0;
            float wLo = (1 - blur) * (1 - x), wHi = (1 - blur) * x;
            if (dryWeights == null || dryWeights.Length != n)
                dryWeights = new float[n];
            for (int i = 0; i < n; i++)
            {
                float d = 0;
                // (a face not looked at yet keeps what it had: a new mesh of as many faces, an engine's fan turned, is as
                // dry as it was till its recompute is done)
                if (dryState[i] >= 0)
                {
                    if (blur > 0)
                        for (int k = 0; k < 5; k++)
                        {
                            bool[] c = simplexDry[k];
                            if (c.Length > 0 && c[i])
                                d += w[k];
                        }
                    if (blur < 1)
                    {
                        if (levelLo.Length > 0 && levelLo[i])
                            d += wLo;
                        if (levelHi.Length > 0 && levelHi[i])
                            d += wHi;
                    }
                }
                dryWeights[i] = d;
            }
            return dryWeights;
        }

        private void Face(Matrix4x4 m, int i, out Vector3 a, out Vector3 e1, out Vector3 e2)
        {
            a = m.MultiplyPoint3x4(localVerts[tris[3 * i]]);
            e1 = m.MultiplyPoint3x4(localVerts[tris[3 * i + 1]]) - a;
            e2 = m.MultiplyPoint3x4(localVerts[tris[3 * i + 2]]) - a;
        }

        // directions over a hemisphere about +z: the normal, then rings 85, 65 and 35 deg off it
        private static readonly Vector3[] HemiDirs = Hemisphere();

        private static Vector3[] Hemisphere()
        {
            var d = new List<Vector3> { Vector3.forward };
            foreach ((float deg, int count) in new[] { (85f, 12), (65f, 8), (35f, 6) })
                for (int k = 0; k < count; k++)
                {
                    float az = (k + 0.5f) * 2 * Mathf.PI / count, el = deg * Mathf.Deg2Rad;
                    d.Add(new Vector3(Mathf.Sin(el) * Mathf.Cos(az), Mathf.Sin(el) * Mathf.Sin(az), Mathf.Cos(el)));
                }
            return d.ToArray();
        }

        // the face's frame: its centre just off it, its normal, two axes across it (false: no area)
        private static bool FaceFrame(Vector3 a, Vector3 e1, Vector3 e2, out Vector3 o, out Vector3 nn, out Vector3 b1, out Vector3 b2)
        {
            nn = Vector3.Cross(e1, e2);
            o = b1 = b2 = Vector3.zero;
            if (nn.sqrMagnitude < 1e-12f)
                return false;
            nn.Normalize();
            o = a + (e1 + e2) / 3 + nn * 1e-3f;
            b1 = Vector3.Cross(nn, Math.Abs(nn.x) < 0.9f ? Vector3.right : Vector3.up).normalized;
            b2 = Vector3.Cross(nn, b1);
            return true;
        }

        // any ray over the face's half meets bvh
        private static bool Blocked(TriangleBvh bvh, Vector3 a, Vector3 e1, Vector3 e2, int self)
        {
            if (!FaceFrame(a, e1, e2, out Vector3 o, out Vector3 nn, out Vector3 b1, out Vector3 b2))
                return false;
            foreach (Vector3 d in HemiDirs)
                if (bvh.AnyHit(o, b1 * d.x + b2 * d.y + nn * d.z, self))
                    return true;
            return false;
        }

        // the sea reaches the face (DryFaces): SeaRays of its level and downward rays meet nothing (not one: a mesh of
        // pieces may have cracks, CustomProceduralParts' convex collider pieces), or one rises clear to a surface that is
        // open (OpenSurfaceRays of its 8 level rays meet nothing: a pocket under the water opening upward is wet); a
        // face under no water, too. reach: the face's rays over its half as cast once (DryFaces' dryReach; null: cast
        // them now), for a face whose middle is under (its rays from there); memo: the surface's openness by OpenCell
        // in this recompute (null: look every time)
        private const int SeaRays = 2, OpenSurfaceRays = 3;

        private static bool SeaReaches(TriangleBvh bvh, Vector3 a, Vector3 e1, Vector3 e2, int self, Vector3 up, float level, out bool surfaced,
                                       float[] reach, int face, Dictionary<long, bool> memo)
        {
            surfaced = false;
            if (!FaceFrame(a, e1, e2, out Vector3 o, out Vector3 nn, out Vector3 b1, out Vector3 b2))
                return true;
            float depth = level - Vector3.Dot(o, up);
            if (depth <= 0)
            {
                reach = null;   // (from another point than its middle)
                // its middle out of the water: from near its deepest corner (the part of it under; a big face across the
                // waterline, an open boat's floor as it planes, was all wet for its middle in the air)
                Vector3 deep = a;
                foreach (Vector3 c in new[] { a + e1, a + e2 })
                    if (Vector3.Dot(c, up) < Vector3.Dot(deep, up))
                        deep = c;
                o = Vector3.Lerp(o - nn * 1e-3f, deep, 0.8f) + nn * 1e-3f;
                depth = level - Vector3.Dot(o, up);
                if (depth <= 0)
                    return true;
            }
            Vector3 l1 = Vector3.Cross(up, Math.Abs(up.x) < 0.9f ? Vector3.right : Vector3.forward).normalized, l2 = Vector3.Cross(up, l1);
            int found = 0;
            // level and downward rays first: the sea under the water, the commonest way in
            int hn = HemiDirs.Length;
            for (int pass = 0; pass < 2; pass++)
                for (int hk = 0; hk < hn; hk++)
                {
                    Vector3 h = HemiDirs[hk];
                    Vector3 d = b1 * h.x + b2 * h.y + nn * h.z;
                    float du = Vector3.Dot(d, up);
                    bool rising = du > 0.02f;
                    if (rising != (pass == 1))
                        continue;
                    float ts = rising ? depth / du : float.PositiveInfinity;
                    bool hits;
                    if (reach != null)
                        hits = reach[face * hn + hk] < ts;
                    else
                    {
                        ProfileDryHemiRays++;
                        dryWork++;
                        hits = bvh.AnyHit(o, d, self, ts);
                    }
                    if (!rising)
                    {
                        if (!hits && ++found >= SeaRays)
                            return true;
                        continue;
                    }
                    if (hits)
                        continue;
                    surfaced = true;
                    // up to the surface clear: is the surface there open (its level rays from just under it meet
                    // nothing)? (just under: never below the face itself)
                    Vector3 q = o + d * ts - up * Math.Min(0.01f, 0.5f * depth);
                    long cell = 0;
                    if (memo != null)
                    {
                        cell = (long)Mathf.RoundToInt(Vector3.Dot(q, l1) / OpenCell) * 4000037L + Mathf.RoundToInt(Vector3.Dot(q, l2) / OpenCell);
                        if (memo.TryGetValue(cell, out bool was))
                        {
                            if (was)
                                return true;
                            continue;
                        }
                    }
                    int open = 0;
                    for (int k = 0; k < 8 && open < OpenSurfaceRays; k++)
                    {
                        float az = k * Mathf.PI / 4;
                        ProfileDryOpenRays++;
                        dryWork++;
                        if (!bvh.AnyHit(q, l1 * Mathf.Cos(az) + l2 * Mathf.Sin(az), -1))
                            open++;
                    }
                    if (memo != null)
                        memo[cell] = open >= OpenSurfaceRays;
                    if (open >= OpenSurfaceRays)   // (an open surface over it: the sea, one ray enough)
                        return true;
                }
            return false;
        }

        /// <summary>
        /// Every mesh of a vessel's parts (their PartHydrodynamics', dry ones too) in one triangle BVH, in the root
        /// part's space, for DryFaces. Built again when the vessel's parts change, a mesh changes, or a part's
        /// designed place does (a hinge's travel: orgPos / orgRot, PoseMove / PoseTurn, looked at once in PoseEvery s;
        /// a joint's flex is no change).
        /// </summary>
        internal sealed class VesselMeshes
        {
            private static readonly Dictionary<Vessel, VesselMeshes> All = new Dictionary<Vessel, VesselMeshes>();
            private static float prunedAt;

            public TriangleBvh Bvh { get; private set; }
            // (from one count over every vessel's: a vessel split off starts its own, and its parts' dry faces kept for
            // the meshes they had with the other must not match)
            public long Version { get; private set; }
            private static long builds;
            private readonly Vessel vessel;
            // a part's first triangle in the BVH and its faces' place there as they were put in (flex since moves the
            // part, not the BVH: its own faces are matched to their copies)
            private readonly Dictionary<PartHydrodynamics, (int index, Matrix4x4 toBvh)> baseOf =
                new Dictionary<PartHydrodynamics, (int, Matrix4x4)>();
            private readonly List<(PartHydrodynamics hd, int meshVersion, Matrix4x4 org)> members =
                new List<(PartHydrodynamics, int, Matrix4x4)>();
            private Part root;
            private int structure = -1;
            private float checkedAt = float.NegativeInfinity, posesAt = float.NegativeInfinity;

            private VesselMeshes(Vessel v) => vessel = v;

            public static VesselMeshes For(Vessel v)
            {
                if (v == null)
                    return null;
                if (Time.time - prunedAt > 10)
                {
                    prunedAt = Time.time;
                    foreach (Vessel gone in All.Keys.Where(k => k == null || !k.loaded).ToList())
                        All.Remove(gone);
                }
                if (!All.TryGetValue(v, out VesselMeshes m))
                    All[v] = m = new VesselMeshes(v);
                m.Ensure();
                return m.Bvh != null ? m : null;
            }

            public bool BaseOf(PartHydrodynamics hd, out int index, out Matrix4x4 toBvh)
            {
                bool found = baseOf.TryGetValue(hd, out var b);
                index = b.index;
                toBvh = found ? b.toBvh : Matrix4x4.identity;
                return found;
            }

            private Matrix4x4 Org(Part p) =>
                Matrix4x4.TRS(root.orgPos, root.orgRot, Vector3.one).inverse * Matrix4x4.TRS(p.orgPos, p.orgRot, Vector3.one);

            private void Ensure()
            {
                // (once a physics step: every wet part asks)
                if (Time.fixedTime == checkedAt && Bvh != null)
                    return;
                checkedAt = Time.fixedTime;
                HookStructure();
                bool stale = Bvh == null || structure != structureVersion || !ReferenceEquals(root, vessel.rootPart);
                if (!stale)
                    foreach (var m in members)
                        if (m.hd.meshVersion != m.meshVersion)
                        {
                            stale = true;
                            break;
                        }
                if (!stale && Time.time - posesAt > PoseEvery)
                {
                    posesAt = Time.time;
                    foreach (var m in members)
                    {
                        Matrix4x4 now = Org(m.hd.part);
                        bool turned = false;
                        for (int c = 0; c < 3 && !turned; c++)
                            turned = (now.GetColumn(c) - m.org.GetColumn(c)).sqrMagnitude > PoseTurn * PoseTurn;
                        if (turned || (now.GetColumn(3) - m.org.GetColumn(3)).magnitude > PoseMove)
                        {
                            stale = true;
                            break;
                        }
                    }
                }
                if (stale)
                    Build();
            }

            private void Build()
            {
                long t0 = Stopwatch.GetTimestamp();
                structure = structureVersion;
                root = vessel.rootPart;
                posesAt = Time.time;
                members.Clear();
                baseOf.Clear();
                Bvh = null;
                if (root == null)
                    return;
                var ta = new List<Vector3>();
                var te1 = new List<Vector3>();
                var te2 = new List<Vector3>();
                Matrix4x4 toRoot = root.partTransform.worldToLocalMatrix;
                foreach (Part p in vessel.parts)
                {
                    PartHydrodynamics hd = p.Modules.GetModule<FARAeroPartModule>()?.EnsureHydrodynamics();
                    if (hd == null || !hd.EnsureMesh())
                        continue;
                    Matrix4x4 m = toRoot * p.partTransform.localToWorldMatrix;
                    baseOf[hd] = (ta.Count, m);
                    members.Add((hd, hd.meshVersion, Org(p)));
                    for (int i = 0; i + 2 < hd.tris.Length; i += 3)
                    {
                        Vector3 a = m.MultiplyPoint3x4(hd.localVerts[hd.tris[i]]);
                        ta.Add(a);
                        te1.Add(m.MultiplyPoint3x4(hd.localVerts[hd.tris[i + 1]]) - a);
                        te2.Add(m.MultiplyPoint3x4(hd.localVerts[hd.tris[i + 2]]) - a);
                    }
                }
                Bvh = new TriangleBvh(ta.ToArray(), te1.ToArray(), te2.ToArray());
                Version = ++builds;
                double ms = (Stopwatch.GetTimestamp() - t0) * 1000.0 / Stopwatch.Frequency;
                FARLogger.Info($"Hydrodynamics of {vessel.vesselName}: {members.Count} parts' meshes, {ta.Count} triangles, for the faces they seal in ({ms:F0} ms)");
            }
        }

        /// <summary>
        /// This part's faces that the water cannot reach for the parts joined to it (two joints out, those with meshes):
        /// every ray from the face over the half it looks into (DropEnclosed's) meets this part's mesh or
        /// one of theirs. A Mk3 cargo bay is open at its ends, its hollow closed by the parts there: its inside, and their
        /// end caps facing into it, no part sees closed on its own (DropEnclosed), so their flow terms took the water in
        /// it (a planing floor in the bay, a stagnation face on each cap). Its own mesh alone too: a face folded into
        /// the body (a loft pleated where its sections change in a short way, the 11-A's sternpost: faces there looking
        /// forward inside it, a stagnation drag doubling its resistance at 9 deg trim) sees only its own part's inside.
        /// Null: none. Recomputed when this mesh or a
        /// neighbour's changes, or a neighbour moves from its place (a hinge, a servo).
        /// </summary>
        private bool[] Shadowed()
        {
            long key = ShadowKey();
            poseWhy = key != shadowKey ? "meshes changed" : "";
            if (key == shadowKey && (Time.time - shadowBuiltAt < PoseEvery || !PosesMoved()))
                return shadowed;
            // made ahead for these meshes (Prewarm), else made here
            ShadowBuild b = key != shadowKey ? TakeShadowJob(key) : null;
            InstallShadow(b ?? BuildShadow(CaptureShadow(key)));
            return shadowed;
        }

        // its neighbours two joints out with meshes (nb; a cargo bay open at both ends: the part beyond it closes what
        // this one's cap faces into), and the key of its mesh's and theirs
        private long ShadowKey()
        {
            FindNear();
            nb.Clear();
            foreach (FARAeroPartModule m in nearModules)
            {
                PartHydrodynamics hq = m != null ? m.Hydrodynamics : null;
                if (hq != null && hq.tris.Length > 0)
                    nb.Add(hq);
            }
            long key = meshVersion;
            foreach (PartHydrodynamics hq in nb)
                key = key * 1000003 + hq.meshVersion * 7919 + hq.part.GetInstanceID();
            return key;
        }

        // this part's mesh and its neighbours' (nb), where they are in its space, on the main thread, for BuildShadow
        private sealed class ShadowCapture
        {
            public long Key;
            public int Version, CapStart;
            public Vector3[] Verts;
            public int[] Tris;
            public readonly List<(Vector3[] verts, int[] tris, Matrix4x4 pose, Matrix4x4 org)> Near =
                new List<(Vector3[], int[], Matrix4x4, Matrix4x4)>();
        }

        private sealed class ShadowBuild
        {
            public long Key;
            public int Version, Count, Neighbours, CapStart;
            public bool[] Result;
            public TriangleBvh Bvh;
            public List<Matrix4x4> Poses, OrgPoses;
            public long Ticks;
        }

        private ShadowCapture CaptureShadow(long key)
        {
            var c = new ShadowCapture { Key = key, Version = meshVersion, CapStart = capStart, Verts = localVerts, Tris = tris };
            Matrix4x4 toMe = part.partTransform.worldToLocalMatrix;
            foreach (PartHydrodynamics hq in nb)
                c.Near.Add((hq.localVerts, hq.tris, toMe * hq.part.partTransform.localToWorldMatrix, OrgPose(hq.part)));
            return c;
        }

        // every triangle in this part's space, its own first (their indices its faces'), then its neighbours', and its
        // own faces closed in by them. No Unity objects: any thread
        private static ShadowBuild BuildShadow(ShadowCapture c)
        {
            long t0 = Stopwatch.GetTimestamp();
            var b = new ShadowBuild
            {
                Key = c.Key, Version = c.Version, Neighbours = c.Near.Count, CapStart = c.CapStart,
                Poses = new List<Matrix4x4>(c.Near.Count), OrgPoses = new List<Matrix4x4>(c.Near.Count),
            };
            if (c.Tris.Length == 0)
                return b;
            int total = c.Tris.Length / 3;
            foreach (var q in c.Near)
                total += q.tris.Length / 3;
            var ta = new Vector3[total]; var te1 = new Vector3[total]; var te2 = new Vector3[total];
            int at = 0;
            void Mesh(Vector3[] lv, int[] lt, Matrix4x4 m)
            {
                for (int i = 0; i + 2 < lt.Length; i += 3)
                {
                    Vector3 p0 = m.MultiplyPoint3x4(lv[lt[i]]), p1 = m.MultiplyPoint3x4(lv[lt[i + 1]]), p2 = m.MultiplyPoint3x4(lv[lt[i + 2]]);
                    ta[at] = p0; te1[at] = p1 - p0; te2[at] = p2 - p0;
                    at++;
                }
            }
            Mesh(c.Verts, c.Tris, Matrix4x4.identity);
            foreach (var q in c.Near)
            {
                b.Poses.Add(q.pose);
                b.OrgPoses.Add(q.org);
                Mesh(q.verts, q.tris, q.pose);
            }
            b.Bvh = new TriangleBvh(ta, te1, te2);
            int ownCount = c.Tris.Length / 3;
            var result = new bool[ownCount];
            for (int i = 0; i < ownCount && i < c.CapStart; i++)
                if (Enclosed(b.Bvh, ta[i], te1[i], te2[i], i))
                {
                    result[i] = true;
                    b.Count++;
                }
            if (b.Count > 0)
                b.Result = result;
            b.Ticks = Stopwatch.GetTimestamp() - t0;
            return b;
        }

        // BuildShadow's result as the part's (on the main thread)
        private void InstallShadow(ShadowBuild b)
        {
            shadowBuiltAt = Time.time;
            shadowKey = b.Key;
            shadowed = b.Result;
            shadowBvh = b.Bvh;
            shadowPoses.Clear();
            shadowPoses.AddRange(b.Poses);
            shadowOrgPoses.Clear();
            shadowOrgPoses.AddRange(b.OrgPoses);
            leeCache.Clear();
            ProfileShadowBuilds++;
            ProfileShadowTicks += b.Ticks;
            ProfileShadowMaxTicks = Math.Max(ProfileShadowMaxTicks, b.Ticks);
            // (logged when it changes what is closed in, or is slow)
            double ms = b.Ticks * 1000.0 / Stopwatch.Frequency;
            if (b.Count != shadowLogged || ms > 20)
                FARLogger.Info($"Hydrodynamics of {part.partInfo?.name}: {b.Count} of {b.CapStart} faces closed in with {b.Neighbours} neighbours ({ms:F0} ms; {poseWhy})");
            shadowLogged = b.Count;
        }

        private static double SignedVolume(List<Vector3> verts, List<int> t)
        {
            double v = 0;
            for (int i = 0; i + 2 < t.Count; i += 3)
                v += Vector3.Dot(verts[t[i]], Vector3.Cross(verts[t[i + 1]], verts[t[i + 2]])) / 6.0;
            return v;
        }

        private static readonly float Cos50 = Mathf.Cos(50 * Mathf.Deg2Rad), Sin50 = Mathf.Sin(50 * Mathf.Deg2Rad);

        // a face (corner a, edges e1 and e2; self, its index in bvh) closed in by bvh's triangles: rays from just off it
        // along its normal and six around that 50 deg off all meet them. One with no area: not
        private static bool Enclosed(TriangleBvh bvh, Vector3 a, Vector3 e1, Vector3 e2, int self)
        {
            Vector3 nn = Vector3.Cross(e1, e2);
            if (nn.sqrMagnitude < 1e-12f)
                return false;
            nn.Normalize();
            Vector3 o = a + (e1 + e2) / 3 + nn * 1e-3f;
            Vector3 b1 = Vector3.Cross(nn, Math.Abs(nn.x) < 0.9f ? Vector3.right : Vector3.up).normalized, b2 = Vector3.Cross(nn, b1);
            if (!bvh.AnyHit(o, nn, self))
                return false;
            for (int k = 0; k < 6; k++)
            {
                float ang = k * Mathf.PI / 3;
                if (!bvh.AnyHit(o, nn * Cos50 + (b1 * Mathf.Cos(ang) + b2 * Mathf.Sin(ang)) * Sin50, self))
                    return false;
            }
            return true;
        }

        /// <summary>
        /// The faces of a part's mesh that no water reaches: a cargo bay's inside (its base and its doors, each a closed
        /// thin shell, together closing in its bay), a piece's faces inside another's. A face is enclosed when rays
        /// from it over the half it looks into (its normal, and six around it 50 degrees off) all meet the mesh again:
        /// one on the outside sees out along its normal, or in a hollow (a boat's well, a corner) out of its open side.
        /// Dropped (the caps' start moved down by the cap faces dropped), the rest the part's outer skin: its volume the
        /// space it closes, the bay's air with it, and its neighbours' faces against it in contact with it (a point
        /// just off them inside it, not in its hollow). Returns how many were dropped.
        /// </summary>
        internal static int DropEnclosed(List<Vector3> verts, List<int> t, ref int capStart)
        {
            int n = t.Count / 3;
            var a = new Vector3[n];
            var e1 = new Vector3[n];
            var e2 = new Vector3[n];
            for (int i = 0; i < n; i++)
            {
                a[i] = verts[t[3 * i]];
                e1[i] = verts[t[3 * i + 1]] - a[i];
                e2[i] = verts[t[3 * i + 2]] - a[i];
            }
            var bvh = new TriangleBvh(a, e1, e2);
            var keep = new bool[n];
            int dropped = 0, droppedCaps = 0;
            for (int i = 0; i < n; i++)
            {
                bool enclosed = Enclosed(bvh, a[i], e1[i], e2[i], i);
                keep[i] = !enclosed;
                if (enclosed)
                {
                    dropped++;
                    if (i >= capStart)
                        droppedCaps++;
                }
            }
            if (dropped == 0)
                return 0;
            var kept = new List<int>(t.Count - 3 * dropped);
            for (int i = 0; i < n; i++)
                if (keep[i])
                    kept.AddRange(new[] { t[3 * i], t[3 * i + 1], t[3 * i + 2] });
            capStart -= dropped - droppedCaps;
            t.Clear();
            t.AddRange(kept);
            return dropped;
        }

        /// <summary>
        /// Caps the mesh's open edges: its boundary (each edge's triangles' sides one way less those the other, the
        /// vertices welded where its pieces meet) walked into loops, each fanned from its middle. The mesh with them is
        /// closed: its pressure integrates to the displaced water's weight, straight up (exact for a flat gap, as a
        /// wing's root or tip; a T-join's sliver caps to nothing). Returns the caps' area; loops: how many.
        /// </summary>
        private static double CapOpenEdges(List<Vector3> verts, List<int> t, out int loops, out double roughArea)
        {
            loops = 0;
            roughArea = 0;
            int nv = verts.Count;
            var weld = new int[nv];
            var at = new Dictionary<(int, int, int), int>(nv);
            for (int i = 0; i < nv; i++)
            {
                Vector3 v = verts[i] / WeldTolerance;
                var key = (Mathf.RoundToInt(v.x), Mathf.RoundToInt(v.y), Mathf.RoundToInt(v.z));
                if (!at.TryGetValue(key, out int w))
                    at[key] = w = i;
                weld[i] = w;
            }
            // each edge's net count, lower vertex to higher
            var net = new Dictionary<(int, int), int>();
            void Side(int a, int b)
            {
                if (a == b)
                    return;
                var key = a < b ? (a, b) : (b, a);
                net.TryGetValue(key, out int n);
                net[key] = n + (a < b ? 1 : -1);
            }
            int nt = t.Count;
            for (int i = 0; i + 2 < nt; i += 3)
            {
                int a = weld[t[i]], b = weld[t[i + 1]], c = weld[t[i + 2]];
                Side(a, b);
                Side(b, c);
                Side(c, a);
            }
            var outOf = new Dictionary<int, List<int>>();
            int open = 0;
            foreach (var kv in net)
                for (int k = 0; k < Math.Abs(kv.Value); k++)
                {
                    int a = kv.Value > 0 ? kv.Key.Item1 : kv.Key.Item2, b = kv.Value > 0 ? kv.Key.Item2 : kv.Key.Item1;
                    if (!outOf.TryGetValue(a, out var list))
                        outOf[a] = list = new List<int>(2);
                    list.Add(b);
                    open++;
                }
            if (open == 0)
                return 0;

            // the boundary of a set of triangles is closed (as many sides into each vertex as out): walked from any
            // vertex, a loop comes back to it
            double capArea = 0;
            var loop = new List<int>();
            foreach (int start in new List<int>(outOf.Keys))
                while (outOf.TryGetValue(start, out var first) && first.Count > 0)
                {
                    loop.Clear();
                    int cur = start;
                    while (loop.Count <= open && outOf.TryGetValue(cur, out var nexts) && nexts.Count > 0)
                    {
                        loop.Add(cur);
                        int next = nexts[nexts.Count - 1];
                        nexts.RemoveAt(nexts.Count - 1);
                        cur = next;
                        if (cur == start)
                            break;
                    }
                    if (cur != start || loop.Count < 3)
                        continue;
                    Vector3 mid = Vector3.zero;
                    foreach (int k in loop)
                        mid += verts[k];
                    mid /= loop.Count;
                    int c = verts.Count;
                    verts.Add(mid);
                    // the surface's boundary runs a to b: the cap's runs b to a
                    double loopArea = 0;
                    Vector3 normal = Vector3.zero;
                    for (int k = 0; k < loop.Count; k++)
                    {
                        int a = loop[k], b = loop[(k + 1) % loop.Count];
                        t.Add(c);
                        t.Add(b);
                        t.Add(a);
                        Vector3 n2 = Vector3.Cross(verts[b] - mid, verts[a] - mid);
                        loopArea += 0.5 * n2.magnitude;
                        normal += n2;
                    }
                    capArea += loopArea;
                    // flat: every point of the loop within FlatCapFlatness of its size off its plane
                    float size = 0, off = 0;
                    if (normal.sqrMagnitude > 0)
                    {
                        normal.Normalize();
                        foreach (int k in loop)
                        {
                            size = Math.Max(size, (verts[k] - mid).magnitude);
                            off = Math.Max(off, Math.Abs(Vector3.Dot(verts[k] - mid, normal)));
                        }
                    }
                    if (normal.sqrMagnitude == 0 || off > FlatCapFlatness * size)
                        roughArea += loopArea;
                    loops++;
                }
            return capArea;
        }

        private static void AddMesh(Vector3[] mv, int[] mt, Matrix4x4 toPart, List<Vector3> verts, List<int> t)
        {
            bool flip = toPart.determinant < 0;
            int offset = verts.Count;
            foreach (Vector3 v in mv)
                verts.Add(toPart.MultiplyPoint3x4(v));
            for (int i = 0; i + 2 < mt.Length; i += 3)
            {
                t.Add(offset + mt[i]);
                t.Add(offset + (flip ? mt[i + 2] : mt[i + 1]));
                t.Add(offset + (flip ? mt[i + 1] : mt[i + 2]));
            }
        }

        // stock's buoyancy force per unit of part.buoyancy, as last seen (N)
        private double stockPerUnit = -1;

        // the share of the mesh's area (its caps aside) inside the wet parts it is joined to, as the last step found it:
        // an engine's casing sunk into a hull, its open ends with it
        private double buriedShare;
        private float[] faceArea;

        /// <summary>
        ///     A part whose mesh is not closed keeps stock's buoyancy, held to what it could displace: the smaller of its
        ///     mesh's bounding box and the mesh its open edges capped close (rho g V times its submerged share), less the
        ///     share of it buried in the parts it is joined to. Stock's for a procedural part can be its prefab's (a 2 kg
        ///     B9 wing panel was given 3.6 MN, 360 m3 of water, and blew off as it went under); a part's box is its whole
        ///     extent (a propeller's, its spinner and blade roots 1.2 m across: 1.7 m3 on a submarine's tail, standing it
        ///     on its nose), where its capped mesh is its body; and a part sunk into a hull (an engine's casing) displaces
        ///     only what sticks out. Neither is ever more than stock's own: an ordinary part's is not touched. Through
        ///     part.buoyancy (stock applies it): its force per unit of that from the step before.
        /// </summary>
        private void HoldStockBuoyancy(double rho)
        {
            if (StockBuoyancy < 0)
                StockBuoyancy = CfgBuoyancy();
            double stock = part.partBuoyancy.lastBuoyantForce.magnitude * 1000;
            if (part.buoyancy > 1e-4 && stock > 0)
                stockPerUnit = stock / part.buoyancy;
            if (stockPerUnit <= 0)
                return;
            Vector3 scale = part.partTransform.lossyScale;
            Vector3 size = Vector3.Scale(localBounds.size, scale);
            double volume = Math.Abs(size.x * size.y * size.z);
            double meshVolume = MeshVolume * Math.Abs(scale.x * scale.y * scale.z);
            if (meshVolume > 0)
                volume = Math.Min(volume, meshVolume);
            volume *= 1 - buriedShare;
            double cap = rho * Gravity * volume * part.submergedPortion;
            part.buoyancy = (float)(StockBuoyancy * Math.Min(1, cap / Math.Max(1e-9, stockPerUnit * StockBuoyancy)));
        }

        // the part's cfg buoyancy: as FARAeroPartModule had it before holding stock's to the drag cube's box (a B9
        // panel's is scaled to a thousandth or so while it is dry; taken as it stood, its pressure buoyancy was too)
        private float CfgBuoyancy()
        {
            FARAeroPartModule m = part.Modules.GetModule<FARAeroPartModule>();
            return m != null ? m.CfgBuoyancy : part.buoyancy;
        }

        /// <summary>Gives the part its stock buoyancy back (the model off, or the mesh not closed).</summary>
        public void RestoreStockBuoyancy()
        {
            if (StockBuoyancy >= 0)
                part.buoyancy = StockBuoyancy;
            StockBuoyancy = -1;
        }

        internal void Clear(bool keepLastHull = false)
        {
            if (!keepLastHull)
                LastHull = null;
            LastForce = LastMomentumForce = LastFrictionForce = LastImpactForce = LastCrossflowForce = LastHydrostaticForce = LastWaveForce = LastHydrostaticTorque = LastTorque = Vector3.zero;
            LastRadiationForce = Vector3.zero;
            LastWettedArea = LastPlanform = LastWettedLength = 0;
            LastStrips = 0;
            LastLimiter = 1;
            Hull = null;
            PolyVerts.Clear();
            PolyCounts.Clear();
            PolyNormals.Clear();
            PolyTris.Clear();
            HsForces.Clear();
            HsTorques.Clear();
            HsPoints.Clear();
        }

        /// <summary>Clears the last step's results, and says whether the part can be wet this step.</summary>
        internal bool Prepare()
        {
            Clear(true);
            Vessel vessel = part.vessel;
            if (part.rb == null || vessel == null || part.submergedPortion <= 0)
            {
                LastHull = null;
                return false;
            }
            CelestialBody body = vessel.mainBody;
            return body != null && body.ocean && EnsureMesh();
        }

        // the triangles of this part whose outside lies in the other part (they meet there), computed once per pair:
        // the parts are joined, so they keep their places
        private (int[] tris, int[] dry) ContactsWith(PartHydrodynamics other)
        {
            if (contacts.TryGetValue(other, out var c) && c.version == meshVersion && c.otherVersion == other.meshVersion)
                return (c.tris, c.dry);
            long t0 = Stopwatch.GetTimestamp();
            int[] found = null, dry = null;
            if (other.OwnsBuoyancy)
            {
                Matrix4x4 toOther = other.part.partTransform.worldToLocalMatrix * part.partTransform.localToWorldMatrix;
                Bounds ob = other.localBounds;
                ob.Expand(2 * ContactProbe);
                if (ob.Intersects(GeometryMesh.TransformBounds(localBounds, toOther)))
                {
                    var list = new List<int>();
                    var dryList = new List<int>();
                    for (int i = 0; i + 2 < tris.Length; i += 3)
                    {
                        Vector3 a = localVerts[tris[i]], b = localVerts[tris[i + 1]], cc = localVerts[tris[i + 2]];
                        Vector3 n = Vector3.Cross(b - a, cc - a);
                        if (n.sqrMagnitude < 1e-12f)
                        {
                            dryList.Add(i / 3);     // (no area, no pressure: it does not keep a sealed part wet)
                            continue;
                        }
                        Vector3 mid = (a + b + cc) / 3;
                        Vector3 q = toOther.MultiplyPoint3x4(mid + n.normalized * ContactProbe);
                        if (!ob.Contains(q) || !other.Inside(q))
                            continue;
                        list.Add(i / 3);
                        if (!other.FacesAgainst(toOther.MultiplyPoint3x4(mid), toOther.MultiplyVector(n).normalized))
                            dryList.Add(i / 3);
                    }
                    if (list.Count > 0)
                        found = list.ToArray();
                    if (dryList.Count > 0)
                        dry = dryList.ToArray();
                }
            }
            contacts[other] = (meshVersion, other.meshVersion, found, dry);
            ProfileContactPairs++;
            ProfileContactTicks += Stopwatch.GetTimestamp() - t0;
            return (found, dry);
        }

        // a face of this mesh against a point q (part space) of another's face with normal n: facing it (normals
        // opposed) and crossing the line through q along n within ContactTouch of it
        private bool FacesAgainst(Vector3 q, Vector3 n)
        {
            for (int i = 0; i + 2 < tris.Length; i += 3)
            {
                Vector3 a = localVerts[tris[i]], e1 = localVerts[tris[i + 1]] - a, e2 = localVerts[tris[i + 2]] - a;
                Vector3 fn = Vector3.Cross(e1, e2);
                if (Vector3.Dot(fn, n) > -0.5f * fn.magnitude)
                    continue;
                if (TriangleBvh.Ray(q, n, a, e1, e2, out float d) && Math.Abs(d) < ContactTouch)
                    return true;
            }
            return false;
        }

        // a point in part space inside the closed mesh: a ray's crossings are odd
        private bool Inside(Vector3 q)
        {
            var dir = new Vector3(0.3713907f, 0.5570860f, 0.7427813f);
            int crossings = 0;
            for (int i = 0; i + 2 < tris.Length; i += 3)
            {
                Vector3 a = localVerts[tris[i]], e1 = localVerts[tris[i + 1]] - a, e2 = localVerts[tris[i + 2]] - a;
                if (TriangleBvh.Ray(q, dir, a, e1, e2, out float d) && d > 0)
                    crossings++;
            }
            return (crossings & 1) == 1;
        }

        /// <summary>
        /// Clips the part's mesh at the water: its wet polygons (contact faces left out) for the hull's strips, and the
        /// hydrostatic pressure on every wet piece (contact faces too: the other part's face cancels them, or the
        /// overlap counts twice), unless the part is sealed inside others (a ballast in a hull adds no buoyancy). wet: the
        /// other wet parts of the vessel. Returns whether anything is under the water.
        /// </summary>
        internal bool Gather(List<PartHydrodynamics> wet)
        {
            gatherCount++;
            long t0 = Stopwatch.GetTimestamp();
            Vessel vessel = part.vessel;
            CelestialBody body = vessel.mainBody;
            double rho = body.oceanDensity * 1000;
            Transform tf = part.partTransform;
            Vector3 p0 = tf.position;
            Origin = p0;
            Vector3 up = (Vector3)(((Vector3d)p0 - body.position).normalized);
            // the water's surface as stock's buoyancy has it: the vessel's offset plus the part's own water level (0 on a
            // flat sea; Scatterer's wave interactions set it to the wave's height under the part's origin)
            double level = vessel.waterOffset + (part.partBuoyancy != null ? part.partBuoyancy.waterLevel : 0);
            double depth0 = level - FlightGlobals.getAltitudeAtPos((Vector3d)p0, body);
            OriginDepth = (float)depth0;

            Matrix4x4 l2w = tf.localToWorldMatrix;
            bool any = false;
            float top = float.MaxValue, bottom = float.MinValue;
            for (int i = 0; i < localVerts.Length; i++)
            {
                Vector3 w = l2w.MultiplyPoint3x4(localVerts[i]);
                worldVerts[i] = w;
                float d = (float)(depth0 - Vector3.Dot(w - p0, up));
                depths[i] = d;
                any |= d > 0;
                top = Math.Min(top, d);
                bottom = Math.Max(bottom, d);
            }
            // the part's buoyancy, whether its mesh finds water or not (KSP may have the part under where its mesh is
            // not): stock's off where its pressure gives it, else held to its mesh's box
            // (buoyancy from shape off: stock's as it is)
            if (!FARDebugValues.shapeBuoyancy)
            {
                if (StockBuoyancy >= 0)
                    RestoreStockBuoyancy();
            }
            else if (OwnsBuoyancy && StockBuoyancy < 0)
            {
                StockBuoyancy = CfgBuoyancy();
                part.buoyancy = 0;
            }
            Gravity = FlightGlobals.getGeeForceAtPosition((Vector3d)p0).magnitude;
            if (!OwnsBuoyancy && FARDebugValues.shapeBuoyancy && part.partBuoyancy != null)
                HoldStockBuoyancy(rho);
            if (!any)
            {
                ProfileGatherTicks += Stopwatch.GetTimestamp() - t0;
                return false;
            }

            // the faces closed in by the part and its neighbours (a cargo bay's inside, an end cap facing into it): no
            // flow on them (their pressure kept: each part's buoyancy its own)
            bool[] shadow = Foil ? null : Shadowed();
            // the faces the sea doesn't reach (an open boat's hollow, a skin of plates' inside): no water on them at all.
            // Past its own mesh, or a hull plate's past the vessel's: a hull of other parts keeps each part's buoyancy its
            // own, as it was built for (a submarine's sail, a wing's seams: hollows that are no air tank)
            float[] dryF = OwnsBuoyancy ? DryFaces(up, depth0) : null;

            // the faces that meet another wet part this step
            stamp++;
            bool anyContact = false;
            foreach (PartHydrodynamics o in wet)
            {
                if (ReferenceEquals(o, this))
                    continue;
                (int[] c, int[] dry) = ContactsWith(o);
                if (c == null)
                    continue;
                anyContact = true;
                foreach (int k in c)
                    contactStamp[k] = stamp;
                if (dry != null)
                    foreach (int k in dry)
                        dryStamp[k] = stamp;
            }
            // sealed inside other parts: every face (its caps aside) dry
            bool sealedIn = anyContact;
            for (int k = 0; sealedIn && k < capStart; k++)
                sealedIn = dryStamp[k] == stamp;
            // (a mesh not closed: how much of it is buried, for its stock buoyancy's hold)
            if (!OwnsBuoyancy)
            {
                if (faceArea == null || faceArea.Length != capStart)
                {
                    faceArea = new float[capStart];
                    for (int k = 0; k < capStart; k++)
                    {
                        Vector3 a = localVerts[tris[3 * k]];
                        faceArea[k] = 0.5f * Vector3.Cross(localVerts[tris[3 * k + 1]] - a, localVerts[tris[3 * k + 2]] - a).magnitude;
                    }
                }
                double all = 0, buried = 0;
                for (int k = 0; k < capStart; k++)
                {
                    all += faceArea[k];
                    if (anyContact && dryStamp[k] == stamp)
                        buried += faceArea[k];
                }
                buriedShare = all > 0 ? buried / all : 0;
            }

            Vector3 com = part.rb.worldCenterOfMass;
            float scale = (float)(rho * Gravity);
            // (what is left open once its edges are capped: a weld missed, a loop not closed; nothing, usually)
            // the cap a nearly closed mesh lacks (its area vector -leakArea), at the mesh's middle: without it the pressure
            // on the rest pushes by depth times the leak (kN at a submarine's depth from a few cm2). With all of the mesh
            // under (the gap may be out of the water otherwise, where it has no pressure, and near the surface the leak's
            // error is small), faded in as the last 5% of its height goes under
            float leakIn = Mathf.Clamp01(1 + top / Math.Max(1e-3f, 0.05f * (bottom - top)));
            if (OwnsBuoyancy && !sealedIn && leakIn > 0 && leakArea.sqrMagnitude > 0)
            {
                Vector3 at = l2w.MultiplyPoint3x4(localBounds.center);
                float d = (float)Math.Max(0, depth0 - Vector3.Dot(at - p0, up));
                if (d > 0)
                {
                    Vector3 f = l2w.MultiplyVector(leakArea) * (scale * d * leakIn);
                    HsForces.Add(f);
                    HsTorques.Add(Vector3.Cross(at - com, f));
                    HsPoints.Add(at);
                }
            }

            for (int i = 0; i + 2 < tris.Length; i += 3)
            {
                int a = tris[i], b = tris[i + 1], c = tris[i + 2];
                if (depths[a] <= 0 && depths[b] <= 0 && depths[c] <= 0)
                    continue;
                ProfileTrianglesTested++;
                Vector3 n = Vector3.Cross(worldVerts[b] - worldVerts[a], worldVerts[c] - worldVerts[a]);
                float n2 = n.sqrMagnitude;
                if (n2 < 1e-12f)
                    continue;
                n /= Mathf.Sqrt(n2);
                scratchA.Clear();
                ClipUnderwater(worldVerts[a], depths[a], worldVerts[b], depths[b], worldVerts[c], depths[c], scratchA);
                if (scratchA.Count < 3)
                    continue;
                // (a part sealed inside others is dry: no pressure)
                // (a sealed face looking into another wet part keeps its pressure: the other's face against it
                // cancels it, and each part's buoyancy stays its own, so no part feels the water's level push; only a
                // face sealed in over air, a void the parts close in, loses it)
                if (OwnsBuoyancy && !sealedIn)
                {
                    // hydrostatic pressure rho g depth on the wet piece, integrated exactly: linear over each fan
                    // triangle, so its force is A mean(p) and its first moment A/12 (sum p_i r_i + sum p_i sum r_i)
                    // (the centroid would put a long, sloping piece's force too far up it); on a closed surface it
                    // sums to the displaced water's weight at the center of buoyancy.
                    // A dry face (out of the sea's reach) loses only its pressure's vertical part: a hollow's dry faces
                    // under the level, capped there, close a surface whose pressure is straight up, so dry faces take
                    // away buoyancy, never push sideways. The rays may find only some of a hollow's faces dry (a
                    // cockpit's or a docking port's recess), and their whole pressure taken away pushed a floating
                    // wreck sideways (up to a kN on a 2.5 t piece: drifting and turning on still water). Partly dry (the
                    // level between its step's dry and wet, DryWeights), that share of it; flow on it while it's mostly wet
                    float dryness = dryF != null && !(anyContact && contactStamp[i / 3] == stamp) ? dryF[i / 3] : 0;
                    Vector3 pn = dryness > 0 ? n - up * (Vector3.Dot(n, up) * dryness) : n;
                    Vector3 o = scratchA[0];
                    float po = (float)Math.Max(0, depth0 - Vector3.Dot(o - p0, up));
                    for (int j = 1; j + 1 < scratchA.Count; j++)
                    {
                        Vector3 q1 = scratchA[j], q2 = scratchA[j + 1];
                        float ta = 0.5f * Vector3.Dot(Vector3.Cross(q1 - o, q2 - o), n);
                        if (ta <= 0)
                            continue;
                        float p1 = (float)Math.Max(0, depth0 - Vector3.Dot(q1 - p0, up));
                        float p2 = (float)Math.Max(0, depth0 - Vector3.Dot(q2 - p0, up));
                        float ps = po + p1 + p2;
                        if (ps <= 0)
                            continue;
                        Vector3 ro = o - com, r1 = q1 - com, r2 = q2 - com;
                        Vector3 moment = (po * ro + p1 * r1 + p2 * r2 + ps * (ro + r1 + r2)) * (ta / 12f);  // integral of depth * r
                        HsForces.Add(-pn * (scale * ta * ps / 3f));
                        HsTorques.Add(Vector3.Cross(moment * scale, -pn));
                        HsPoints.Add((o + q1 + q2) / 3f);
                    }
                }
                if (Foil || i / 3 >= capStart || anyContact && contactStamp[i / 3] == stamp || shadow != null && shadow[i / 3] ||
                    dryF != null && dryF[i / 3] >= 0.5f)
                    continue;
                PolyVerts.AddRange(scratchA);
                PolyCounts.Add(scratchA.Count);
                PolyNormals.Add(n);
                PolyTris.Add(i / 3);
            }
            ProfilePolygons += PolyCounts.Count;
            ProfileGatherTicks += Stopwatch.GetTimestamp() - t0;
            return PolyCounts.Count > 0 || HsForces.Count > 0;
        }

        private static void ClipUnderwater(Vector3 a, float da, Vector3 b, float db, Vector3 c, float dc, List<Vector3> into)
        {
            Edge(a, da, b, db, into);
            Edge(b, db, c, dc, into);
            Edge(c, dc, a, da, into);
        }

        // Sutherland-Hodgman against depth > 0: emits the start vertex if under, and the crossing
        private static void Edge(Vector3 p, float dp, Vector3 q, float dq, List<Vector3> into)
        {
            if (dp > 0)
                into.Add(p);
            if (dp > 0 != dq > 0)
                into.Add(Vector3.Lerp(p, q, dp / (dp - dq)));
        }
    }

    /// <summary>A hull's last step: the parts of it, its wetted length and planform, the limiter, its strips.</summary>
    internal sealed class HullResult
    {
        public readonly List<PartHydrodynamics> Parts = new List<PartHydrodynamics>();
        public double WettedLength, Planform, Limiter = 1;
        public double Surface = 1;   // at the water's surface (1) or wholly under it (0): its sections', planform-weighted
        // its displacement model (PartHydrodynamics.Displacement): the planing model's share (1: all of it), C_LB, its
        // hull form (waterline length, beam, draft m; volume m3; prismatic; half angle of entrance deg; transom
        // m2) and its resistance past friction (N, before the share: wave, transom, form)
        public double PlaningWeight = 1, CLb, FormL, FormB, FormT, FormVol, FormCp, FormIE, FormAT, Rw, Rtr, Rform;
        public int Strips;
        public readonly List<(double x, double width, double ma, double v, double jump, double load, bool separated, Vector3 point)> StripData =
            new List<(double, double, double, double, double, double, bool, Vector3)>();
        // its first wake's line as the afterbody meets it (where it starts along the flow from the first part's origin,
        // its depth there, its fall aft; m), lagged by the water's time along the hull, and when; NaN: none
        internal double WakeX = double.NaN, WakeD, WakeS, WakeTime = double.NaN;
        internal PartHydrodynamics WakeOf;   // the hull it was (its first part)
    }

    /// <summary>
    /// A vessel's water forces for one physics step: its wet parts gathered (FARAeroPartModule.ApplyForces), grouped
    /// into hulls, and each hull's strips solved and its forces put on its parts.
    /// </summary>
    internal sealed class VesselHydrodynamics
    {
        private const double KinematicViscosity = 1.19e-6;
        private const float WaterlineBand = 0.01f;   // m: a wet point this near the surface is on the waterline
        private readonly List<PartHydrodynamics> pending = new List<PartHydrodynamics>();
        private readonly List<PartHydrodynamics> wet = new List<PartHydrodynamics>();
        private readonly List<HullResult> hulls = new List<HullResult>();
        private int[] groupOf = Array.Empty<int>();
        private float[] range = Array.Empty<float>();   // per wet part: x min, x max, y min, y max in the vessel's flow frame

        private Strip[] strips = new Strip[PartHydrodynamics.MaxStrips];
        private Strip[] tops = new Strip[PartHydrodynamics.MaxStrips];   // under the water: the top's mirrored strips
        // under the water: the sides' (faces looking left, right across the flow), their spans up and down
        private Strip[] ports = new Strip[PartHydrodynamics.MaxStrips], stbds = new Strip[PartHydrodynamics.MaxStrips];
        private Strip[][] mirrored;
        private Strip[][] Mirrored => mirrored ??= new[] { tops, ports, stbds };
        // each strip's section: its shallowest and deepest wet point (m below the water), and at the surface (1) or under it (0)
        private readonly float[] secTop = new float[PartHydrodynamics.MaxStrips], secBottom = new float[PartHydrodynamics.MaxStrips];
        // (radiation damping: each strip's bottom's lateral extent, its planform and its planform-weighted vertical speed)
        private readonly float[] radLo = new float[PartHydrodynamics.MaxStrips], radHi = new float[PartHydrodynamics.MaxStrips];
        private readonly double[] radArea = new double[PartHydrodynamics.MaxStrips], radW = new double[PartHydrodynamics.MaxStrips];
        private readonly double[] sec = new double[PartHydrodynamics.MaxStrips];
        // each section's area across the flow (m2; its wet surface's r.n over twice its length: a closed section's)
        private readonly double[] secArea = new double[PartHydrodynamics.MaxStrips];
        // (the displacement model: each section's area under the water's surface, closed by it, m2 times twice its
        // length; its waterline's extent across, m)
        private readonly double[] secWl = new double[PartHydrodynamics.MaxStrips];
        private readonly float[] wlLo = new float[PartHydrodynamics.MaxStrips], wlHi = new float[PartHydrodynamics.MaxStrips];
        // the wet pieces, put in their strips once their sections' sec is known
        private struct Piece
        {
            public int Part, Strip, Tri;
            public float Area, Down, Lat, Vn, Axial;
            public Vector3 N, Centroid, V;
            public Vector2 SpanAcross, SpanUp;
        }
        private readonly List<Piece> pieces = new List<Piece>();
        private readonly List<Vector3> scratchA = new List<Vector3>(8), scratchB = new List<Vector3>(8);

        private struct Share
        {
            public int Part;
            public double Planform;
            public Vector3 CentroidSum;
            public Vector3 Friction, FrictionPoint;
            public double FrictionWeight, WettedArea;
        }

        private struct Strip
        {
            public List<Vector2> Spans;  // lateral extents of its downward-facing pieces, merged into wetted widths
            public Share[] Shares;       // each part's piece of it
            public int ShareCount;
            public double Planform;      // downward-facing area projected on the water plane
            public Vector3 NormalSum;    // area-weighted outward normals of the downward-facing pieces
            public Vector3 CentroidSum;  // planform-weighted centroids
            public Vector3 VelocitySum;  // planform-weighted point velocities
            public double Jump;          // U * d(m_a V) at this strip (N)
            public double JumpSteady;    // its share from the hull's speed alone (V from U along the flow; not heave or pitch rate)
            public double Load;          // the normal force it ends up carrying (N)
            public double Crossflow;     // the crossflow share of Load (N)
            public Vector3 Normal, Point;
            public double V, Width;
            public double Ma;            // its added mass per length (kg/m)
            public double SubLoad;       // under the water: its own U d(m_a V) (the afterbody's recovered share) and crossflow (N)
            public double SubCrossflow;  // the crossflow share of SubLoad (N)
            public bool Separated;       // its m_a V well below the run's peak: the flow has left the bottom
            public float WakeDepth;      // behind a run: the depth of its wake's surface here (m; -1: none, the flow on it)
        }

        public void Add(PartHydrodynamics hd) => pending.Add(hd);

        // the crush cap (PartHydrodynamics.CrushG): the scale on the wet foils' forces (set each step by Crush, used by
        // the next ones: a foil's force goes on as it is computed, before or after the hulls'), and their raw forces
        // since the last Crush (kN, on the part each goes on)
        public double CrushScale = 1;
        private readonly List<Part> foilParts = new List<Part>();
        private readonly List<Vector3d> foilForces = new List<Vector3d>();
        private readonly Dictionary<Part, Vector3d> loadOf = new Dictionary<Part, Vector3d>();
        public double LastCrushTotal;   // (kN, the last step's raw joint load)
        public double LastCrushLimit;   // (kN, what the joints could carry)
        public double CrushLeast = 1;   // the least scale the cap has put on (the vessel's worst crush so far)
        public double CrushDv;          // the joint load the cap has taken off so far, per the vessel's mass (m/s)
        public double Flood;            // the share of the wet parts' buoyancy lost to flooding (0 to FloodMax)
        private bool solvedThisStep;

        public void AddFoil(Part p, Vector3d force)
        {
            foilParts.Add(p);
            foilForces.Add(force);
        }

        /// <summary>
        /// The crush cap, once this step's hull forces are on. The load the vessel's joints carry: each part's water force
        /// past what its own mass takes of the vessel's acceleration from them, half the sum of those (all of it carried
        /// from the parts the water pushes to those it doesn't; none on a vessel of one part, or one loaded evenly). Past
        /// what the joints hold (an airframe's strength going with its cross-section, its weight with its volume:
        /// CrushG of the weight of a CrushRefMass vessel, scaled by (mass / CrushRefMass)^(2/3)), this step's hull forces
        /// are scaled down to it (each part's LastForce at its CoM and LastTorque taken back by the share over it) and
        /// the foils' next ones. The load taken off, per the vessel's mass, floods it (FloodStartDv to FloodFullDv).
        /// </summary>
        public void Crush(Vessel vessel)
        {
            if (PartHydrodynamics.CrushG <= 0)
            {
                foilParts.Clear();
                foilForces.Clear();
                CrushScale = 1;
                return;
            }
            loadOf.Clear();
            for (int i = 0; i < foilParts.Count; i++)
                if (foilParts[i] != null)
                    loadOf[foilParts[i]] = (loadOf.TryGetValue(foilParts[i], out Vector3d was) ? was : Vector3d.zero) + foilForces[i];
            foilParts.Clear();
            foilForces.Clear();
            if (solvedThisStep)
                foreach (PartHydrodynamics hd in wet)
                    if (hd.part != null && hd.LastForce != Vector3.zero)
                        loadOf[hd.part] = (loadOf.TryGetValue(hd.part, out Vector3d was) ? was : Vector3d.zero) + (Vector3d)hd.LastForce;
            // (rigidbody masses: t; kN / t is m/s2)
            double mass = 0;
            Vector3d sum = Vector3d.zero;
            foreach (Part p in vessel.parts)
                if (p.rb != null)
                {
                    mass += p.rb.mass;
                    if (loadOf.TryGetValue(p, out Vector3d f))
                        sum += f;
                }
            double joint = 0;
            if (mass > 0 && loadOf.Count > 0)
            {
                Vector3d accel = sum / mass;
                foreach (Part p in vessel.parts)
                    if (p.rb != null)
                        joint += ((loadOf.TryGetValue(p, out Vector3d f) ? f : Vector3d.zero) - accel * p.rb.mass).magnitude;
                joint *= 0.5;
            }
            double refMass = Math.Max(1e-3, PartHydrodynamics.CrushRefMass);
            double limit = PartHydrodynamics.CrushG * 9.80665 * refMass * Math.Pow(Math.Max(1e-6, mass) / refMass, 2.0 / 3);
            LastCrushTotal = joint;
            LastCrushLimit = limit;
            double s = joint > limit ? limit / joint : 1;
            CrushScale = s;
            CrushLeast = Math.Min(CrushLeast, s);
            if (!solvedThisStep)
                return;
            if (s < 1 && mass > 0)
                CrushDv += (joint - limit) * TimeWarp.fixedDeltaTime / mass;
            // flooding: toward its share of the crush so far, the buoyancy (the parts' own, or stock's) taken back by it
            double floodTo = PartHydrodynamics.FloodMax *
                             Math.Max(0, Math.Min(1, (CrushDv - PartHydrodynamics.FloodStartDv) /
                                                     Math.Max(1e-3, PartHydrodynamics.FloodFullDv - PartHydrodynamics.FloodStartDv)));
            if (Flood < floodTo)
                Flood += (floodTo - Flood) * Math.Min(1, TimeWarp.fixedDeltaTime / Math.Max(1e-3, PartHydrodynamics.FloodTau));
            if (Flood > 1e-4)
            {
                float f = (float)Flood;
                foreach (PartHydrodynamics hd in wet)
                {
                    if (hd.part == null || hd.part.rb == null)
                        continue;
                    if (hd.OwnsBuoyancy)
                    {
                        hd.part.AddForce((Vector3d)(-hd.LastHydrostaticForce * f));
                        hd.part.AddTorque((Vector3d)(-hd.LastHydrostaticTorque * f));
                        hd.LastHydrostaticForce *= 1 - f;
                        hd.LastHydrostaticTorque *= 1 - f;
                    }
                    else if (hd.part.partBuoyancy != null)
                        hd.part.AddForceAtPosition((Vector3d)(-hd.part.partBuoyancy.lastBuoyantForce * f),
                                                   (Vector3d)hd.part.partBuoyancy.lastForcePosition);
                }
            }
            if (s >= 1)
                return;
            float back = (float)(1 - s);
            foreach (PartHydrodynamics hd in wet)
                if (hd.LastForce != Vector3.zero && hd.part != null && hd.part.rb != null)
                {
                    hd.part.AddForce((Vector3d)(-hd.LastForce * back));
                    hd.part.AddTorque((Vector3d)(-hd.LastTorque * back));
                    hd.LastForce *= (float)s;
                    hd.LastTorque *= (float)s;
                }
        }

        /// <summary>Solves and applies this step's water forces on the parts added since the last call.</summary>
        public void Solve(Vessel vessel)
        {
            solvedThisStep = false;
            if (pending.Count == 0)
                return;
            long t0 = Stopwatch.GetTimestamp();
            wet.Clear();
            foreach (PartHydrodynamics hd in pending)
                if (hd.Prepare())
                    wet.Add(hd);
            pending.Clear();
            if (wet.Count == 0)
                return;
            PartHydrodynamics.ProfileSteps++;
            long g0 = PartHydrodynamics.ProfileGatherTicks;
            for (int i = wet.Count - 1; i >= 0; i--)
                if (!wet[i].Gather(wet))
                {
                    wet[i].LastHull = null;
                    wet.RemoveAt(i);
                }
            long gathered = PartHydrodynamics.ProfileGatherTicks - g0;
            if (wet.Count > 0)
            {
                Group(vessel);
                foreach (HullResult h in hulls)
                {
                    SolveHull(h, vessel);
                    ApplyHullDamping(h);
                }
                solvedThisStep = true;
            }
            PartHydrodynamics.ProfileSolveTicks += Stopwatch.GetTimestamp() - t0 - gathered;
        }

        // hulls: wet parts whose wet surfaces share a lane of water (overlap across the flow) and touch along it
        private void Group(Vessel vessel)
        {
            int n = wet.Count;
            if (groupOf.Length < n)
            {
                groupOf = new int[n];
                range = new float[4 * n];
            }
            Vector3 frame = Krakensbane.GetFrameVelocity();
            Vector3 up = (Vector3)vessel.upAxis;
            Vector3 vel = Vector3.zero;
            double m = 0;
            foreach (PartHydrodynamics hd in wet)
            {
                vel += hd.part.rb.velocity * hd.part.rb.mass;
                m += hd.part.rb.mass;
            }
            vel = m > 0 ? vel / (float)m + frame : frame;
            Vector3 xHat = Vector3.ProjectOnPlane(vel, up);
            xHat = xHat.sqrMagnitude > 0.0025f ? xHat.normalized : Vector3.ProjectOnPlane(vessel.transform.up, up).normalized;
            if (xHat.sqrMagnitude < 0.5f)
                xHat = Vector3.ProjectOnPlane(vessel.transform.forward, up).normalized;
            Vector3 yHat = Vector3.Cross(up, xHat);
            Vector3 o = (Vector3)vessel.CoMD;
            for (int i = 0; i < n; i++)
            {
                groupOf[i] = i;
                float x0 = float.MaxValue, x1 = float.MinValue, y0 = float.MaxValue, y1 = float.MinValue;
                foreach (Vector3 p in wet[i].PolyVerts)
                {
                    float x = Vector3.Dot(p - o, xHat), y = Vector3.Dot(p - o, yHat);
                    x0 = Math.Min(x0, x);
                    x1 = Math.Max(x1, x);
                    y0 = Math.Min(y0, y);
                    y1 = Math.Max(y1, y);
                }
                range[4 * i] = x0;
                range[4 * i + 1] = x1;
                range[4 * i + 2] = y0;
                range[4 * i + 3] = y1;
            }
            float xTol = (float)PartHydrodynamics.StripLength, yTol = 0.02f;
            for (int i = 0; i < n; i++)
            {
                if (wet[i].PolyCounts.Count == 0)
                    continue;
                for (int j = i + 1; j < n; j++)
                {
                    if (wet[j].PolyCounts.Count == 0)
                        continue;
                    if (range[4 * i] > range[4 * j + 1] + xTol || range[4 * j] > range[4 * i + 1] + xTol ||
                        range[4 * i + 2] > range[4 * j + 3] + yTol || range[4 * j + 2] > range[4 * i + 3] + yTol)
                        continue;
                    int a = Root(i), b = Root(j);
                    if (a != b)
                        groupOf[Math.Max(a, b)] = Math.Min(a, b);
                }
            }
            int used = 0;
            for (int i = 0; i < n; i++)
            {
                int r = Root(i);
                if (r != i)
                    continue;
                if (hulls.Count <= used)
                    hulls.Add(new HullResult());
                HullResult h = hulls[used++];
                h.Parts.Clear();
                for (int j = i; j < n; j++)
                    if (Root(j) == i)
                        h.Parts.Add(wet[j]);
            }
            hulls.RemoveRange(used, hulls.Count - used);
        }

        private static void ProfilePiece(long t0) => PartHydrodynamics.ProfilePieceTicks += Stopwatch.GetTimestamp() - t0;

        private int Root(int i)
        {
            while (groupOf[i] != i)
                i = groupOf[i] = groupOf[groupOf[i]];
            return i;
        }

        private void SolveHull(HullResult hull, Vessel vessel)
        {
            List<PartHydrodynamics> parts = hull.Parts;
            PartHydrodynamics first = parts[0];
            // (a foil's own group, or parts with no bottom to strip, host no foil: LastHull set once strips are found)
            foreach (PartHydrodynamics hd in parts)
            {
                hd.Hull = hull;
                hd.LastHull = null;
            }
            hull.WettedLength = hull.Planform = 0;
            hull.Surface = 1;
            hull.Limiter = 1;
            if (!ReferenceEquals(hull.WakeOf, first))
            {
                hull.WakeX = double.NaN;
                hull.WakeOf = first;
            }
            hull.Strips = 0;
            hull.StripData.Clear();

            CelestialBody body = vessel.mainBody;
            double rho = body.oceanDensity * 1000;
            Vector3 p0 = first.Origin;
            Vector3 up = (Vector3)(((Vector3d)p0 - body.position).normalized);
            Vector3 frame = Krakensbane.GetFrameVelocity();
            // the flow: the hull's own (its parts' mass-weighted velocity)
            Vector3 vCom = Vector3.zero;
            float hullMass = 0;
            foreach (PartHydrodynamics hd in parts)
            {
                vCom += hd.part.rb.velocity * hd.part.rb.mass;
                hullMass += hd.part.rb.mass;
            }
            vCom = (hullMass > 0 ? vCom / hullMass : first.part.rb.velocity) + frame;
            Vector3 vh = vCom - up * Vector3.Dot(vCom, up);
            float U = vh.magnitude;
            Transform tf = first.part.partTransform;
            Vector3 xHat = U > 0.05f ? vh / U : Vector3.ProjectOnPlane(tf.up, up).normalized;
            if (xHat.sqrMagnitude < 0.5f)
                xHat = Vector3.ProjectOnPlane(tf.forward, up).normalized;

            float xMin = float.MaxValue, xMax = float.MinValue;
            foreach (PartHydrodynamics hd in parts)
                foreach (Vector3 v in hd.PolyVerts)
                {
                    float x = Vector3.Dot(v - p0, xHat);
                    xMin = Math.Min(xMin, x);
                    xMax = Math.Max(xMax, x);
                }
            if (xMax - xMin < 1e-4f)
            {
                // no wetted bottom to strip (only contact faces, or a sliver): the parts' buoyancy alone
                foreach (PartHydrodynamics hd in parts)
                    if (hd.OwnsBuoyancy && hd.HsForces.Count > 0)
                    {
                        Vector3 hsF = Vector3.zero, hsT = Vector3.zero;
                        for (int i = 0; i < hd.HsForces.Count; i++)
                        {
                            hsF += hd.HsForces[i];
                            hsT += hd.HsTorques[i];
                        }
                        float keep = (hd.StockBuoyancy >= 0 ? hd.StockBuoyancy : 1) * 0.001f;
                        hd.LastHydrostaticForce = hsF * keep;
                        hd.part.AddForce((Vector3d)hd.LastHydrostaticForce);
                        hd.LastHydrostaticTorque = hsT * keep;
                        hd.part.AddTorque((Vector3d)hd.LastHydrostaticTorque);
                    }
                return;
            }

            foreach (PartHydrodynamics hd in parts)
                if (!hd.Foil)
                    hd.LastHull = hull;
            double wettedLength = xMax - xMin;
            int nStrips = Mathf.Clamp(Mathf.CeilToInt((float)(wettedLength / PartHydrodynamics.StripLength)),
                                      PartHydrodynamics.MinStrips, PartHydrodynamics.MaxStrips);
            float dx = (float)(wettedLength / nStrips);
            Vector3 yHat = Vector3.Cross(up, xHat);
            for (int k = 0; k < nStrips; k++)
            {
                ResetStrip(ref strips[k]);
                ResetStrip(ref tops[k]);
                ResetStrip(ref ports[k]);
                ResetStrip(ref stbds[k]);
                secTop[k] = float.MaxValue;
                secBottom[k] = float.MinValue;
                secArea[k] = 0;
                secWl[k] = 0;
                wlLo[k] = float.MaxValue;
                wlHi[k] = float.MinValue;
            }
            pieces.Clear();
            float wlXMin = float.MaxValue, wlXMax = float.MinValue, waterAbove = first.OriginDepth;
            double transom = 0;

            double re = Math.Max(1e5, U * wettedLength / KinematicViscosity);
            double lg = Math.Log10(re) - 2;
            double cf = 0.075 / (lg * lg);

            // under the water the top faces are a bottom too (each section's 1 - sec: how far under); at the surface a top
            // face pushed into the water takes impact pressure instead
            var impactOf = new Vector3[parts.Count];
            var torqueOf = new Vector3[parts.Count];   // of LastForce, about each part's CoM (N m)
            var impactTorqueOf = new Vector3[parts.Count];
            var radiationOf = new Vector3[parts.Count];
            long piecesT0 = Stopwatch.GetTimestamp();
            for (int pi = 0; pi < parts.Count; pi++)
            {
                PartHydrodynamics hd = parts[pi];
                Rigidbody rb = hd.part.rb;
                // (its point velocities from its state: GetPointVelocity's, without a call into the engine per piece)
                Vector3 rbVel = rb.velocity + frame, rbOmega = rb.angularVelocity, rbCom = rb.worldCenterOfMass;
                int at = 0;
                for (int poly = 0; poly < hd.PolyCounts.Count; poly++)
                {
                    int count = hd.PolyCounts[poly];
                    Vector3 n = hd.PolyNormals[poly];
                    float down = -Vector3.Dot(n, up);
                    // the strips this polygon spans
                    float pxMin = float.MaxValue, pxMax = float.MinValue;
                    for (int j = 0; j < count; j++)
                    {
                        float x = Vector3.Dot(hd.PolyVerts[at + j] - p0, xHat);
                        pxMin = Math.Min(pxMin, x);
                        pxMax = Math.Max(pxMax, x);
                    }
                    int k0 = Mathf.Clamp((int)((pxMin - xMin) / dx), 0, nStrips - 1);
                    int k1 = Mathf.Clamp((int)((pxMax - xMin) / dx), 0, nStrips - 1);
                    for (int k = k0; k <= k1; k++)
                    {
                        if (k0 == k1)
                        {
                            // (wholly in its strip: as it is)
                            scratchB.Clear();
                            for (int j = 0; j < count; j++)
                                scratchB.Add(hd.PolyVerts[at + j]);
                        }
                        else
                        {
                            scratchA.Clear();
                            for (int j = 0; j < count; j++)
                                scratchA.Add(hd.PolyVerts[at + j]);
                            float lo = xMin + k * dx, hi = lo + dx;
                            ClipSlab(scratchA, scratchB, p0, xHat, lo, hi);
                        }
                        if (scratchB.Count < 3)
                            continue;
                        PolygonAreaCentroid(scratchB, n, out float area, out Vector3 centroid);
                        if (area <= 0)
                            continue;
                        foreach (Vector3 q in scratchB)
                        {
                            float d = hd.OriginDepth - Vector3.Dot(q - hd.Origin, up);   // (its own water level's)
                            secTop[k] = Math.Min(secTop[k], d);
                            secBottom[k] = Math.Max(secBottom[k], d);
                            if (d < WaterlineBand)
                            {
                                float y = Vector3.Dot(q - p0, yHat), xq = Vector3.Dot(q - p0, xHat);
                                wlLo[k] = Math.Min(wlLo[k], y);
                                wlHi[k] = Math.Max(wlHi[k], y);
                                wlXMin = Math.Min(wlXMin, xq);
                                wlXMax = Math.Max(wlXMax, xq);
                            }
                        }

                        Vector3 v = rbVel + Vector3.Cross(rbOmega, centroid - rbCom);
                        float vn = Vector3.Dot(v, n);
                        // skin friction against the surface's own slip through the water
                        Vector3 vt = v - n * vn;
                        float vtm = vt.magnitude;
                        ref Share sh = ref ShareOf(ref strips[k], pi);
                        sh.WettedArea += area;
                        sh.FrictionWeight += area;
                        sh.FrictionPoint += centroid * area;
                        if (vtm > 1e-3f)
                            sh.Friction += -vt * (float)(0.5 * rho * vtm * cf * area);

                        // the piece, for its strips once its section's depth is known: its spans across (the bottom's and
                        // top's) and up and down (a side's); its section's area
                        float yLo = float.MaxValue, yHi = float.MinValue, uLo = float.MaxValue, uHi = float.MinValue;
                        foreach (Vector3 q in scratchB)
                        {
                            float y = Vector3.Dot(q - p0, yHat), u = Vector3.Dot(q - p0, up);
                            yLo = Math.Min(yLo, y);
                            yHi = Math.Max(yHi, y);
                            uLo = Math.Min(uLo, u);
                            uHi = Math.Max(uHi, u);
                        }
                        pieces.Add(new Piece
                        {
                            Part = pi, Strip = k, Tri = hd.PolyTris[poly], Area = area, Down = down, Lat = Vector3.Dot(n, yHat), Vn = vn,
                            Axial = Math.Abs(Vector3.Dot(n, xHat)), N = n, Centroid = centroid, V = v,
                            SpanAcross = new Vector2(yLo, yHi), SpanUp = new Vector2(uLo, uHi)
                        });
                        Vector3 r = centroid - p0;
                        float rn = Vector3.Dot(r - xHat * Vector3.Dot(r, xHat), n - xHat * Vector3.Dot(n, xHat));
                        secArea[k] += area * rn;
                        // (from a point on the water's surface: the section closed by the waterplane)
                        secWl[k] += area * (rn - waterAbove * Vector3.Dot(n, up));
                        // (an immersed transom: the aft-facing faces at the stern)
                        float aft = -Vector3.Dot(n, xHat);
                        if (aft > 0.7f && Vector3.Dot(centroid - p0, xHat) - xMin < 0.05f * wettedLength)
                            transom += area * aft;
                    }
                    at += count;
                }
            }

            // each section at the surface (1: it breaks the water) or under it, fading to none at SubmergedFade of the
            // hull's deepest section's height below the surface
            float height = 0.1f;
            for (int k = 0; k < nStrips; k++)
                if (secBottom[k] > secTop[k])
                    height = Math.Max(height, secBottom[k] - secTop[k]);
            for (int k = 0; k < nStrips; k++)
                sec[k] = secBottom[k] < secTop[k] ? 1 : Math.Max(0, 1 - Math.Max(0, secTop[k]) / (PartHydrodynamics.SubmergedFade * height));

            // the displacement model's hull form and its share against the planing model's (see PartHydrodynamics.Displacement)
            double wPlan = DisplacementForm(hull, nStrips, dx, xMin, wlXMin, wlXMax, transom, U, first.Gravity);

            ProfilePiece(piecesT0);
            long impactT0 = Stopwatch.GetTimestamp();
            // the pieces in their strips: a side's (looking across the flow, under the water), the bottom's or the top's,
            // from FaceThreshold on as far as their section is at the surface, ramped in over a band of 0.1 as far as it
            // is under (at the surface a step, as the planing model has it; under the water a face sinking through the
            // fade comes in by degrees, its area and its span, not all at once); a face exactly on edge in none
            foreach (Piece pc in pieces)
            {
                int k = pc.Strip;
                float t = Math.Max(1e-3f, (float)(PartHydrodynamics.FaceThreshold * sec[k])), band = (float)(0.1 * (1 - sec[k]));
                float Share(float x) => band < 1e-4f ? (x > t ? 1 : 0) : Mathf.Clamp01((x - t) / band);
                float side = Share(Math.Abs(pc.Lat)), bottom = Share(pc.Down), top = Share(-pc.Down);
                if (side > 0)
                    AddPiece(ref (pc.Lat > 0 ? ref stbds[k] : ref ports[k]), pc.Part, pc.Area * Math.Abs(pc.Lat) * side, pc.N, pc.Centroid, pc.V,
                             Shrunk(pc.SpanUp, side));
                if (bottom > 0)
                    AddPiece(ref strips[k], pc.Part, pc.Area * pc.Down * bottom, pc.N, pc.Centroid, pc.V, Shrunk(pc.SpanAcross, bottom));
                else if (top > 0)
                    AddPiece(ref tops[k], pc.Part, pc.Area * -pc.Down * top, pc.N, pc.Centroid, pc.V, Shrunk(pc.SpanAcross, top));

                // a face pushed into the water, as much as the bottom's strip does not take it (and the flow reaches it,
                // Lee): at the surface as much as
                // its section is there; under the water only a bluff one (looking along the flow, |n.x| 0.9 to 1: a flat
                // end's stagnation pressure, its wake not giving it back), a slender body's nose and sides none (their
                // strips take the flow, the pressure on them recovered further aft)
                // (a displacement hull at the surface: its own run into the water at U gives no steady impact, its
                // pressure given back along the hull but for what the displacement model's resistance stands for (its
                // form drag and its entrance angle take a blunt bow; a bulb's or a sonar dome's round nose recovers its
                // stagnation pressure); the face's motion past that, a slam or a heave, still strikes)
                float bluff = Mathf.Clamp01((pc.Axial - 0.9f) / 0.1f);
                float vnImpact = pc.Vn;
                if (wPlan < 1)
                    vnImpact -= (float)(U * Math.Max(0, Vector3.Dot(pc.N, xHat)) * (1 - wPlan) * sec[k]);
                if (vnImpact <= 0)
                    continue;
                float w = (1 - bottom) * (float)(sec[k] + (1 - sec[k]) * bluff);
                if (w <= 0)
                    continue;
                // (the flow must reach it: a face in the lee of the hull, the body right ahead of it upstream, takes no
                // stagnation pressure: a lip behind the 11-A's sternpost, an end cap facing into a cargo bay)
                long leeT0 = Stopwatch.GetTimestamp();
                bool lee = parts[pc.Part].LeeCached(pc.Tri, k, pc.Centroid + pc.N * 0.002f, pc.V, out bool cast);
                PartHydrodynamics.ProfileLeeTicks += Stopwatch.GetTimestamp() - leeT0;
                if (cast)
                    PartHydrodynamics.ProfileLeeRays++;
                if (lee)
                    continue;
                Vector3 f = -pc.N * (float)(0.5 * PartHydrodynamics.ImpactPressureCoefficient * rho * vnImpact * vnImpact * pc.Area * w);
                Rigidbody rb = parts[pc.Part].part.rb;
                impactOf[pc.Part] += f;
                impactTorqueOf[pc.Part] += Vector3.Cross(pc.Centroid - rb.worldCenterOfMass, f);
            }
            // (each part's impact once: its force and its moment about its CoM, as the pieces' at their points)
            for (int pi = 0; pi < parts.Count; pi++)
                if (impactOf[pi] != Vector3.zero)
                {
                    torqueOf[pi] += impactTorqueOf[pi];
                    parts[pi].part.AddForce((Vector3d)impactOf[pi] * 0.001);
                    parts[pi].part.AddTorque((Vector3d)impactTorqueOf[pi] * 0.001);
                }
            PartHydrodynamics.ProfileImpactTicks += Stopwatch.GetTimestamp() - impactT0;

            // radiation damping: on each bottom piece at the surface, against its strip's mean vertical speed (heave and
            // pitch) and RadiationRollShare of its own about that (roll), on its planform
            if (PartHydrodynamics.RadiationDamping > 0)
            {
                for (int k = 0; k < nStrips; k++)
                {
                    radLo[k] = float.MaxValue;
                    radHi[k] = float.MinValue;
                    radArea[k] = radW[k] = 0;
                }
                foreach (Piece pc in pieces)
                    if (pc.Down > 0)
                    {
                        int k = pc.Strip;
                        double a = pc.Area * pc.Down;
                        radLo[k] = Math.Min(radLo[k], pc.SpanAcross.x);
                        radHi[k] = Math.Max(radHi[k], pc.SpanAcross.y);
                        radArea[k] += a;
                        radW[k] += a * Vector3.Dot(pc.V, up);
                    }
                // (the hull's heave: its bottom's mean vertical speed; its shape: wetted length over its widest strip)
                double areaAll = 0, wAll = 0, bMax = 0;
                for (int k = 0; k < nStrips; k++)
                    if (radArea[k] > 0 && radHi[k] > radLo[k])
                    {
                        areaAll += radArea[k];
                        wAll += radW[k];
                        bMax = Math.Max(bMax, radHi[k] - radLo[k]);
                    }
                double wHull = areaAll > 0 ? wAll / areaAll : 0;
                double relief = PartHydrodynamics.LongRelief(wettedLength, bMax);
                double round = PartHydrodynamics.RadiationRoundShare;
                double g = first.Gravity, roll = round + (PartHydrodynamics.RadiationRollShare - round) * relief, pitch = round + (1 - round) * relief;
                var radTorqueOf = new Vector3[parts.Count];
                foreach (Piece pc in pieces)
                {
                    int k = pc.Strip;
                    if (pc.Down <= 0 || sec[k] <= 0 || radArea[k] <= 0 || radHi[k] <= radLo[k])
                        continue;
                    // (heave in full; pitch, the strips' means about it, and roll, each piece about its strip's, by shape)
                    double wMean = radW[k] / radArea[k], w = wHull + pitch * (wMean - wHull) + roll * (Vector3.Dot(pc.V, up) - wMean);
                    // (gone as the hull gets going, on the strip's beam Froude number from RadiationFadeCv: there the
                    // strips' momentum, m_a V from the point velocity, damps its heave and pitch already; both at a
                    // planing hull's C_V 3-5 set NACA 57-B5's free trim 2.4 deg below TN 716's)
                    double b = radHi[k] - radLo[k], cvk = U / Math.Sqrt(g * Math.Max(0.05, b));
                    double fade = 1 - Mathf.SmoothStep(0, 1, (float)((cvk - PartHydrodynamics.RadiationFadeCv) / (1.5 * PartHydrodynamics.RadiationFadeCv)));
                    if (fade <= 0)
                        continue;
                    Vector3 f = -up * (float)(PartHydrodynamics.RadiationDamping * rho * Math.Sqrt(g * b) * w * pc.Area * pc.Down * sec[k] * fade);
                    radiationOf[pc.Part] += f;
                    radTorqueOf[pc.Part] += Vector3.Cross(pc.Centroid - parts[pc.Part].part.rb.worldCenterOfMass, f);
                }
                for (int pi = 0; pi < parts.Count; pi++)
                    if (radiationOf[pi] != Vector3.zero)
                    {
                        torqueOf[pi] += radTorqueOf[pi];
                        parts[pi].part.AddForce((Vector3d)radiationOf[pi] * 0.001);
                        parts[pi].part.AddTorque((Vector3d)radTorqueOf[pi] * 0.001);
                    }
            }

            // (under: the most any wet section is under; each section's own sec blends its terms)
            double under = 0, secSum = 0, secWeight = 0;
            for (int k = 0; k < nStrips; k++)
            {
                if (strips[k].Planform > 0 || tops[k].Planform > 0 || ports[k].Planform > 0 || stbds[k].Planform > 0)
                    under = Math.Max(under, 1 - sec[k]);
                secSum += sec[k] * strips[k].Planform;
                secWeight += strips[k].Planform;
            }
            double surface = secWeight > 0 ? secSum / secWeight : 1;
            hull.Surface = surface;

            // momentum, bottom and (under the water) top and sides
            double ka = PartHydrodynamics.AddedMassCoefficient * rho * Math.PI / 2;
            // (the steady U d(m_a V)/dx alone: strip theory's time derivative, each section's V dm_a/dt as it wets or dries
            // with the hull's heave and pitch (2D+t, Zarnick's), applied explicitly launched a light hull (NACA 11-A's
            // 23 kg tank model, its added mass near its own) out of the water as it was set in it, and did not damp the
            // floatplane's porpoising: the step's ventilation on the trim-dependent wetted beam drove that)
            double stiffness = Momentum(strips, nStrips, ka, rho, U, dx, secTop, secBottom, xHat, hull, xMin, wettedLength, first.Gravity);
            if (under > 0)
            {
                foreach (Strip[] set in Mirrored)
                    Sections(set, nStrips, ka);
                // a section under the water: its added mass from its widths (half-width a across, b up and down) times
                // its area over an ellipse's of them, A / (pi a b): one for an ellipse, and for a faceted one (a 12-sided
                // collider) the same at any roll (its widths change as it turns, its area does not); fading to none at
                // the surface. Its area once however many copies of it the part's meshes hold (the bottom's planform over
                // its merged width, as friction counts them); held within 0.6 - 1.4 (a square's 2/pi rolled 45 deg, a
                // rectangle's 4/pi; beyond: a section not closed, several hulls side by side)
                for (int k = 0; k < nStrips; k++)
                {
                    double a = strips[k].Width / 2, b = (secBottom[k] - secTop[k]) / 2, area = secArea[k] / (2 * dx);
                    if (sec[k] >= 1 || a < 1e-4 || b < 1e-4 || area <= 0)
                        continue;
                    area /= Math.Max(1, strips[k].Planform / (strips[k].Width * dx));
                    double f = Math.Max(0.6, Math.Min(1.4, area / (Math.PI * a * b)));
                    double g = 1 + (f - 1) * (1 - sec[k]);
                    strips[k].Ma *= g;
                    tops[k].Ma *= g;
                    ports[k].Ma *= g;
                    stbds[k].Ma *= g;
                }
                stiffness += under * (MomentumSubmerged(strips, tops, nStrips, rho, U, dx, sec) + MomentumSubmerged(tops, strips, nStrips, rho, U, dx, sec) +
                                            MomentumSubmerged(ports, stbds, nStrips, rho, U, dx, sec) + MomentumSubmerged(stbds, ports, nStrips, rho, U, dx, sec));
            }

            // explicit-step safety: the damping these forces put on the vessel stays well inside one step
            double mass = Math.Max(vessel.totalMass, first.part.rb.mass) * 1000;
            double limiter = Math.Min(1, 0.5 * mass / Math.Max(1e-9, stiffness * TimeWarp.fixedDeltaTime));

            Entry(parts, strips, nStrips, sec, U, xHat, dx, wettedLength, mass, limiter, impactOf, torqueOf);

            if (PartHydrodynamics.RecordStrips)
                for (int k = nStrips - 1; k >= 0; k--)
                {
                    Strip s = strips[k];
                    if (s.Planform > 0)
                        hull.StripData.Add(((nStrips - 1 - k + 0.5) * dx, s.Width, ka * s.Width * s.Width / 4, s.V, s.Jump,
                                            s.Load * limiter, s.Separated, s.Point));
                }

            // each strip's load on the parts in it, each its planform's share at its own centroid there (together the
            // strip's load at its point); friction on the wetted area, as much of it as the bottom's merged width says
            // is not a copy
            // below planing: the momentum loads' share and the squat's suction (LowSpeedLift), by the widest strip's C_V
            double beamWide = 0;
            for (int k = 0; k < nStrips; k++)
                beamWide = Math.Max(beamWide, strips[k].Width);
            double cvWide = U / Math.Sqrt(first.Gravity * Math.Max(0.05, beamWide));
            double rampX = Math.Max(0, Math.Min(1, (cvWide - 1) / Math.Max(0.1, PartHydrodynamics.LowSpeedLiftFullCv - 1)));
            double ramp = rampX * rampX * (3 - 2 * rampX);
            double liftShare = PartHydrodynamics.LowSpeedLift + (1 - PartHydrodynamics.LowSpeedLift) * ramp;
            double suction = PartHydrodynamics.LowSpeedSuction * (1 - ramp) * 0.5 * rho * U * U;   // N/m2 of planform
            double waveShare = PartHydrodynamics.WaveDrag * (1 - ramp) * Math.Min(1, cvWide * cvWide) * surface;   // (at the surface: a hull under the water makes no waves)

            int wetStrips = 0;
            double planformTotal = 0;
            var momentumOf = new Vector3[parts.Count];
            var crossflowOf = new Vector3[parts.Count];
            var frictionOf = new Vector3[parts.Count];
            var wettedOf = new double[parts.Count];
            for (int k = 0; k < nStrips; k++)
            {
                ref Strip s = ref strips[k];
                if (s.Planform > 0)
                    wetStrips++;
                double dup = s.Planform > 0 ? Math.Min(1, s.Width * dx / s.Planform) : 1;
                planformTotal += s.Planform * dup;
                for (int i = 0; i < s.ShareCount; i++)
                {
                    ref Share sh = ref s.Shares[i];
                    PartHydrodynamics hd = parts[sh.Part];
                    if (s.Planform > 0 && sh.Planform > 0)
                    {
                        float w = (float)(sh.Planform / s.Planform);
                        // (liftShare on the momentum's share only: the crossflow, the water's damping, kept)
                        double planing = (s.Load - s.Crossflow) * liftShare + s.Crossflow;
                        double load = under > 0 ? sec[k] * planing + (1 - sec[k]) * s.SubLoad : planing;
                        double cross = under > 0 ? sec[k] * s.Crossflow + (1 - sec[k]) * s.SubCrossflow : s.Crossflow;
                        Vector3 f = AcrossUnder(-s.Normal * (float)(load * limiter) * w, xHat, sec[k]);
                        Vector3 fc = AcrossUnder(-s.Normal * (float)(cross * limiter) * w, xHat, sec[k]);
                        // (a displacement hull at the surface: its strips' pressure along the flow is given back along its
                        // run but for what the displacement model's resistance stands for; their lift and damping kept)
                        if (wPlan < 1)
                        {
                            float keepAxial = (float)((1 - wPlan) * sec[k]);
                            f -= xHat * (Vector3.Dot(f, xHat) * keepAxial);
                            fc -= xHat * (Vector3.Dot(fc, xHat) * keepAxial);
                        }
                        // (the squat: the strip's planform pulled down, as much as its section is at the surface)
                        if (suction > 0)
                            f -= up * (float)(suction * s.Planform * sec[k] * limiter) * w;
                        momentumOf[sh.Part] += f;
                        crossflowOf[sh.Part] += fc;
                        Vector3 at = sh.CentroidSum / (float)sh.Planform;
                        torqueOf[sh.Part] += Vector3.Cross(at - hd.part.rb.worldCenterOfMass, f);
                        hd.part.AddForceAtPosition((Vector3d)f * 0.001, (Vector3d)at);
                    }
                    wettedOf[sh.Part] += sh.WettedArea * dup;
                    if (sh.FrictionWeight <= 0)
                        continue;
                    Vector3 ff = sh.Friction * (float)dup;
                    frictionOf[sh.Part] += ff;
                    Vector3 fat = sh.FrictionPoint / (float)sh.FrictionWeight;
                    torqueOf[sh.Part] += Vector3.Cross(fat - hd.part.rb.worldCenterOfMass, ff);
                    hd.part.AddForceAtPosition((Vector3d)ff * 0.001, (Vector3d)fat);
                }
            }

            // the top's and sides' strips, under the water: their loads on the parts (no friction: the bottom's shares
            // carry it all)
            if (under > 0)
                foreach (Strip[] set in Mirrored)
                {
                    for (int k = 0; k < nStrips; k++)
                    {
                        ref Strip s = ref set[k];
                        double topShare = 1 - sec[k];
                        if (s.Planform <= 0 || topShare <= 0)
                            continue;
                        for (int i = 0; i < s.ShareCount; i++)
                        {
                            ref Share sh = ref s.Shares[i];
                            if (sh.Planform <= 0)
                                continue;
                            PartHydrodynamics hd = parts[sh.Part];
                            float w = (float)(sh.Planform / s.Planform * topShare);
                            Vector3 f = AcrossUnder(-s.Normal * (float)(s.SubLoad * limiter) * w, xHat, sec[k]);
                            momentumOf[sh.Part] += f;
                            crossflowOf[sh.Part] += AcrossUnder(-s.Normal * (float)(s.SubCrossflow * limiter) * w, xHat, sec[k]);
                            Vector3 at = sh.CentroidSum / (float)sh.Planform;
                            torqueOf[sh.Part] += Vector3.Cross(at - hd.part.rb.worldCenterOfMass, f);
                            hd.part.AddForceAtPosition((Vector3d)f * 0.001, (Vector3d)at);
                        }
                    }
                }

            // the displacement model's resistance past friction (as far as the hull is at the surface), on the parts by their
            // wetted area
            double dispDrag = 0, wettedTotal = 0;
            for (int pi = 0; pi < parts.Count; pi++)
                wettedTotal += wettedOf[pi];
            if (wPlan < 1)
            {
                double rf = 0;
                for (int pi = 0; pi < parts.Count; pi++)
                    rf -= Vector3.Dot(frictionOf[pi], xHat);
                dispDrag = DisplacementDrag(hull, U, rho, first.Gravity, Math.Max(0, rf)) * surface;
            }

            // hydrostatics at speed: once the flow leaves the transom dry, the bottom near it carries no hydrostatic
            // pressure (Savitsky's buoyancy term is about half the displacement's; Zarnick scales it by 0.5): the
            // share kept fades from all of it to PlaningBuoyancy from C_V PlaningBuoyancyStartCv to PlaningBuoyancyFullCv on
            // the mean wetted beam
            double take = 0, vented = 0;
            if (planformTotal > 0 && wettedLength > 0)
            {
                double beam = planformTotal / wettedLength;
                double cv = U / Math.Sqrt(first.Gravity * Math.Max(0.05, beam));
                double x = Math.Max(0, Math.Min(1, (cv - PartHydrodynamics.PlaningBuoyancyStartCv) /
                                                   Math.Max(0.1, PartHydrodynamics.PlaningBuoyancyFullCv - PartHydrodynamics.PlaningBuoyancyStartCv)));
                // (planing only: a section under the water keeps all of its buoyancy, and no step there ventilates)
                take = (1 - PartHydrodynamics.PlaningBuoyancy) * x * x * (3 - 2 * x);
                double xv = Math.Max(0, Math.Min(1, (cvWide - PartHydrodynamics.VentStartCv) /
                                                    (PartHydrodynamics.VentFullCv - PartHydrodynamics.VentStartCv)));
                vented = xv * xv * (3 - 2 * xv);
            }
            for (int pi = 0; pi < parts.Count; pi++)
            {
                PartHydrodynamics hd = parts[pi];
                Vector3 hydrostatic = Vector3.zero;
                PartBuoyancy pb = hd.part.partBuoyancy;
                if (hd.OwnsBuoyancy)
                {
                    // the part's own buoyancy: its pressure, times its cfg buoyancy (stock's buoyancyScalar left out); the
                    // separated strips' pressure gone as the step ventilates
                    Vector3 hsForce = Vector3.zero, hsTorque = Vector3.zero;
                    for (int i = 0; i < hd.HsForces.Count; i++)
                    {
                        int k = Mathf.Clamp((int)((Vector3.Dot(hd.HsPoints[i] - p0, xHat) - xMin) / dx), 0, nStrips - 1);
                        // in a wake (behind a run), the share of the pressure the hollow above its surface takes, as the step
                        // ventilates: all of it above the surface, the wake's depth's share of it below
                        float wake = 0;
                        if (strips[k].WakeDepth >= 0)
                        {
                            float depth = hd.OriginDepth - Vector3.Dot(hd.HsPoints[i] - hd.Origin, up);
                            wake = depth <= strips[k].WakeDepth ? 1 : strips[k].WakeDepth / depth;
                        }
                        else if (strips[k].Separated)
                            wake = 1;
                        float w = (float)((1 - take * sec[k]) * (1 - vented * sec[k] * wake));
                        hsForce += hd.HsForces[i] * w;
                        hsTorque += hd.HsTorques[i] * w;
                    }
                    float keep = (float)(hd.StockBuoyancy >= 0 ? hd.StockBuoyancy : 1);
                    hydrostatic = hsForce * (keep * 0.001f);
                    hd.LastHydrostaticTorque = hsTorque * (keep * 0.001f);
                    hd.part.AddForce((Vector3d)hydrostatic);
                    hd.part.AddTorque((Vector3d)hd.LastHydrostaticTorque);
                }
                else if (take > 0 && pb != null && FARDebugValues.shapeBuoyancy)
                {
                    hydrostatic = -pb.lastBuoyantForce * (float)(take * surface);
                    hd.part.AddForceAtPosition((Vector3d)hydrostatic, (Vector3d)pb.lastForcePosition);
                }
                hd.LastHydrostaticForce = hydrostatic;
                // the waves' drag: the planing model's, its share of the displacement (as its hydrostatics hold it up),
                // and the displacement model's by its share of the wetted area; at its CoM (kN)
                Vector3 wave = Vector3.zero;
                double waveKN = 0;
                if (waveShare > 0)
                    waveKN += wPlan * waveShare * Math.Max(0, Vector3.Dot(hydrostatic, up));
                if (dispDrag > 0 && wettedTotal > 0)
                    waveKN += (1 - wPlan) * dispDrag * 0.001 * wettedOf[pi] / wettedTotal;
                if (waveKN > 0)
                {
                    wave = -xHat * (float)waveKN;
                    hd.part.AddForce((Vector3d)wave);
                }
                hd.LastWaveForce = wave;
                hd.LastMomentumForce = (momentumOf[pi] - crossflowOf[pi]) * 0.001f;
                hd.LastCrossflowForce = crossflowOf[pi] * 0.001f;
                hd.LastFrictionForce = frictionOf[pi] * 0.001f;
                hd.LastImpactForce = impactOf[pi] * 0.001f;
                hd.LastRadiationForce = radiationOf[pi] * 0.001f;
                hd.LastTorque = torqueOf[pi] * 0.001f;
                hd.LastForce = (momentumOf[pi] + frictionOf[pi] + impactOf[pi] + radiationOf[pi]) * 0.001f + wave;
                hd.LastWettedArea = wettedOf[pi];
                hd.LastPlanform = planformTotal;
                hd.LastWettedLength = wettedLength;
                hd.LastStrips = wetStrips;
                hd.LastLimiter = limiter;
            }
            hull.WettedLength = wettedLength;
            hull.Planform = planformTotal;
            hull.Limiter = limiter;
            hull.Strips = wetStrips;
        }

        // water entry (von Karman): the water a hull sinks into takes up momentum m_a V as the hull's added mass in heave
        // m_a grows, m_a its bottom strips' (at the surface) times a 3D factor: the strips' sum over an elliptic planform
        // of the wetted length and widest beam against the plate's own (half the elliptic disc's in open water: a disc's
        // 2/pi, a long one's 1). Taken as an inelastic collision with the water newly set moving, so it never pushes the
        // hull back out faster than it came (a light hull: M V dm/(M + m_a)); less what the strips' crossflow drag gives
        // that step (a flat face square on: nearly all of it in the step it touches; a wedge or a ball wetting by degrees:
        // the larger of the two). On each strip by its added mass, along its normal at its parts' centroids. Its added
        // mass last step kept on its parts (the largest of theirs that were wet then: hulls regroup and reorder as parts
        // wet and dry, and a hull taken for new would be struck afresh), the collision with the hull's own parts' mass
        // (a float or a broken-off piece is not driven as the whole vessel)
        internal static bool EntryDebug = false;
        private static void Entry(List<PartHydrodynamics> parts, Strip[] ss, int nStrips,
                                  double[] sec, double U, Vector3 xHat, float dx, double wettedLength, double mass, double limiter,
                                  Vector3[] impactOf, Vector3[] torqueOf)
        {
            double now = Planetarium.GetUniversalTime(), dt = TimeWarp.fixedDeltaTime;
            double sum = 0, vSum = 0, cross = 0, beam = 0;
            for (int k = 0; k < nStrips; k++)
            {
                ref Strip s = ref ss[k];
                if (s.Planform <= 0 || sec[k] <= 0)
                    continue;
                double w = s.Ma * dx * sec[k];
                sum += w;
                vSum += w * (s.V - U * Vector3.Dot(xHat, s.Normal));
                cross += s.Crossflow * sec[k] * limiter;
                beam = Math.Max(beam, s.Width);
            }
            double ma = 0;
            if (sum > 0 && beam > 0 && wettedLength > 0)
            {
                double lx = wettedLength / 2, wy = beam / 2, a = Math.Max(lx, wy), b = Math.Min(lx, wy);
                double h = (a - b) * (a - b) / ((a + b) * (a + b));
                double e2 = Math.PI * (a + b) * (1 + 3 * h / (10 + Math.Sqrt(4 - 3 * h))) / (4 * a);   // E(e)
                ma = PartHydrodynamics.EntryAddedMass * sum * a * b * b / (e2 * lx * wy * wy);
            }
            double before = 0, hullMass = 0;
            bool continued = false;
            foreach (PartHydrodynamics hd in parts)
            {
                if (now - hd.EntryTime < 3 * dt + 1e-6)
                {
                    before = Math.Max(before, hd.EntryMa);
                    continued = true;
                }
                hd.EntryMa = ma;
                hd.EntryTime = now;
                hullMass += hd.part.rb.mass * 1000.0;
            }
            mass = Math.Min(mass, hullMass);
            double vh = sum > 0 ? vSum / sum : 0;
            if (EntryDebug)
                FARLogger.Info($"[entry] t {now:F3} sum {sum:F0} ma {ma:F0} before {before:F0} cont {continued} vh {vh:F2} cross {cross:F0} " +
                               $"mass {mass:F0} len {wettedLength:F2} beam {beam:F2} U {U:F2}");
            if (ma <= before || vh <= 0)
                return;
            double impulse = mass * vh * (ma - before) / (mass + ma) - cross * dt;
            if (impulse <= 0)
                return;
            double f = impulse / dt;
            for (int k = 0; k < nStrips; k++)
            {
                ref Strip s = ref ss[k];
                if (s.Planform <= 0 || sec[k] <= 0)
                    continue;
                double fk = f * s.Ma * dx * sec[k] / sum;
                for (int i = 0; i < s.ShareCount; i++)
                {
                    ref Share sh = ref s.Shares[i];
                    if (sh.Planform <= 0)
                        continue;
                    PartHydrodynamics hd = parts[sh.Part];
                    Vector3 fv = -s.Normal * (float)(fk * sh.Planform / s.Planform);
                    Vector3 at = sh.CentroidSum / (float)sh.Planform;
                    impactOf[sh.Part] += fv;
                    torqueOf[sh.Part] += Vector3.Cross(at - hd.part.rb.worldCenterOfMass, fv);
                    hd.part.AddForceAtPosition((Vector3d)fv * 0.001, (Vector3d)at);
                }
            }
        }

        // the displacement model's hull form (Holtrop's measures) from the strips at the waterline: its length and beam (the
        // wet points on the surface), draft (its largest section's deepest point: not a rudder's, a keel fin's or a sonar
        // dome's), volume, largest section and their centre (the sections closed by the
        // waterplane), the half angle of entrance (the waterline's half-breadth 5% of its length aft of its fore end, as a
        // secant), the immersed transom (the aft-facing faces at the stern). Returns the planing model's share (1: no
        // displacement model: off, no waterline, no volume)
        private double formCm, formCwp, formLcb;
        private double DisplacementForm(HullResult hull, int nStrips, float dx, float xMin, float wlXMin, float wlXMax, double transom,
                                        double U, double g)
        {
            hull.PlaningWeight = 1;
            hull.CLb = hull.FormL = hull.FormB = hull.FormT = hull.FormVol = hull.FormCp = hull.FormIE = hull.FormAT = 0;
            hull.Rw = hull.Rtr = hull.Rform = 0;
            if (!PartHydrodynamics.Displacement || wlXMax - wlXMin < 0.1f)
                return 1;
            double L = wlXMax - wlXMin, B = 0, T = 0, vol = 0, am = 0, moment = 0, awp = 0;
            for (int k = 0; k < nStrips; k++)
            {
                double a = Math.Max(0, secWl[k] / (2 * dx));
                vol += a * dx;
                moment += a * dx * (xMin + (k + 0.5) * dx);
                if (a > am)
                {
                    am = a;
                    T = secBottom[k];
                }
                if (wlHi[k] > wlLo[k])
                {
                    B = Math.Max(B, wlHi[k] - wlLo[k]);
                    awp += (wlHi[k] - wlLo[k]) * dx;
                }
            }
            if (B < 0.05 || T < 0.01 || vol <= 0 || am <= 0)
                return 1;
            // (the half-breadth at each wet strip's aft end, the strip's widest; none at the fore end of the waterline)
            double s = 0.05 * L, xs = wlXMax - s, hb = 0, xPrev = wlXMax, hPrev = 0;
            for (int k = nStrips - 1; k >= 0; k--)
            {
                if (wlHi[k] <= wlLo[k])
                    continue;
                double xe = xMin + k * dx, he = (wlHi[k] - wlLo[k]) / 2;
                if (xe >= xPrev)
                    continue;
                if (xe <= xs)
                {
                    hb = hPrev + (he - hPrev) * (xPrev - xs) / (xPrev - xe);
                    break;
                }
                xPrev = xe;
                hPrev = he;
                hb = he;
            }
            double clb = 2 * g * vol / Math.Max(1e-6, U * U * B * B);
            double x = Math.Log(clb / PartHydrodynamics.PlaningCLb) / Math.Log(PartHydrodynamics.DisplacementCLb / PartHydrodynamics.PlaningCLb);
            x = Math.Max(0, Math.Min(1, x));
            // Holtrop is for a hull going bow first at some speed: none for a slow drift (Fn under 0.03, full from 0.06) or
            // a hull moving sideways or a round one (L/B along the motion under 2, full from 3), where the strip model's
            // crossflow holds the drift and yaw damping. Nor past its ships' speeds (full to Fn 0.45, none from 0.6): a short
            // full hull there climbs its bow wave, trimmed (NACA 57-B-5 free to trim, TN 716 Fig. 4: Holtrop 0.4x at C_V 1.5,
            // the planing model 0.9x)
            double fn = U / Math.Sqrt(g * L), lb = L / B;
            double wDisp = x * x * (3 - 2 * x) * Smooth((fn - 0.03) / 0.03) * Smooth(lb - 2) * (1 - Smooth((fn - 0.45) / 0.15));
            double wPlan = 1 - wDisp;
            hull.PlaningWeight = wPlan;
            hull.CLb = clb;
            hull.FormL = L;
            hull.FormB = B;
            hull.FormT = T;
            hull.FormVol = vol;
            hull.FormCp = vol / (am * L);
            hull.FormIE = Math.Atan2(hb, s) * 180 / Math.PI;
            hull.FormAT = transom;
            formCm = am / (B * T);
            formCwp = awp / (L * B);
            formLcb = (moment / vol - (wlXMin + wlXMax) / 2) / L * 100;
            return wPlan;
        }

        private static double Smooth(double x)
        {
            x = Math.Max(0, Math.Min(1, x));
            return x * x * (3 - 2 * x);
        }

        // Holtrop and Mennen's (1984) resistance past friction for the hull form DisplacementForm found (N): wave making
        // (R_W: its Fn <= 0.4 and >= 0.55 forms, linear between; no bulb), the immersed transom's (R_TR) and the viscous
        // form drag k1 R_F on the friction rf it is given (N). The form held to the range the method's ships span (half
        // angle of entrance to 75 deg, prismatic 0.45 - 0.9, T/B 0.05 - 1.5, L/B from 2.5) and R_W to 0.3 of the weight
        private double DisplacementDrag(HullResult hull, double U, double rho, double g, double rf)
        {
            double L = hull.FormL, B = hull.FormB, T = hull.FormT, V = hull.FormVol, AT = hull.FormAT;
            double Cp = Math.Max(0.45, Math.Min(0.9, hull.FormCp)), Cm = Math.Max(0.3, Math.Min(1, formCm));
            double Cwp = Math.Max(0.4, Math.Min(1, formCwp)), lcb = Math.Max(-10, Math.Min(10, formLcb));
            double iE = Math.Max(1, Math.Min(75, hull.FormIE));
            double LB = Math.Max(2.5, L / B), BL = 1 / LB, TB = Math.Max(0.05, Math.Min(1.5, T / B));
            double Fn = U / Math.Sqrt(g * L);
            if (Fn < 0.02)
                return 0;
            // wave making
            double c7 = BL < 0.11 ? 0.229577 * Math.Pow(BL, 1 / 3.0) : BL < 0.25 ? BL : 0.5 - 0.0625 * LB;
            double c1 = 2223105 * Math.Pow(c7, 3.78613) * Math.Pow(TB, 1.07961) * Math.Pow(90 - iE, -1.37565);
            double c5 = Math.Max(0, 1 - 0.8 * AT / (B * T * Cm));
            double lam = LB < 12 ? 1.446 * Cp - 0.03 * LB : 1.446 * Cp - 0.36;
            double c16 = Cp < 0.8 ? 8.07981 * Cp - 13.8673 * Cp * Cp + 6.984388 * Cp * Cp * Cp : 1.73014 - 0.7067 * Cp;
            double m1 = 0.0140407 * L / T - 1.75254 * Math.Pow(V, 1 / 3.0) / L - 4.79323 * BL - c16;
            double lv = L * L * L / V;
            double c15 = lv < 512 ? -1.69385 : lv > 1726.91 ? 0 : -1.69385 + (L / Math.Pow(V, 1 / 3.0) - 8) / 2.36;
            double c17 = 6919.3 * Math.Pow(Cm, -1.3346) * Math.Pow(V / (L * L * L), 2.00977) * Math.Pow(Math.Max(0.5, LB - 2), 1.40692);
            double m3 = -7.2035 * Math.Pow(BL, 0.326869) * Math.Pow(TB, 0.605375);
            double W = rho * g * V;
            double M4(double f) => c15 * 0.4 * Math.Exp(-0.034 * Math.Pow(f, -3.29));
            double RwA(double f) => c1 * c5 * W * Math.Exp(m1 * Math.Pow(f, -0.9) + M4(f) * Math.Cos(lam / (f * f)));
            double RwB(double f) => c17 * c5 * W * Math.Exp(m3 * Math.Pow(f, -0.9) + M4(f) * Math.Cos(lam / (f * f)));
            double rw = Fn <= 0.4 ? RwA(Fn) : Fn >= 0.55 ? RwB(Fn) : RwA(0.4) + (Fn - 0.4) / 0.15 * (RwB(0.55) - RwA(0.4));
            if (double.IsNaN(rw) || rw < 0)
                rw = 0;
            rw = Math.Min(rw, 0.3 * W);
            // the immersed transom
            double rtr = 0;
            if (AT > 0)
            {
                double fnT = U / Math.Sqrt(2 * g * AT / (B + B * Cwp));
                if (fnT < 5)
                    rtr = 0.5 * rho * U * U * AT * 0.2 * (1 - 0.2 * fnT);
            }
            // the viscous form drag
            double lr = L * Math.Max(0.05, 1 - Cp + 0.06 * Cp * lcb / (4 * Cp - 1));
            double k1 = 0.93 + 0.487118 * Math.Pow(BL, 1.06806) * Math.Pow(T / L, 0.46106) * Math.Pow(L / lr, 0.121563) *
                        Math.Pow(lv, 0.36486) * Math.Pow(1 - Cp, -0.604247);
            k1 = Math.Max(1, Math.Min(1.8, k1));
            hull.Rw = rw;
            hull.Rtr = rtr;
            hull.Rform = (k1 - 1) * rf;
            return rw + rtr + hull.Rform;
        }

        // a strip's force with its share along the flow (xHat) taken off as far as its section is under the water
        // (sec 0: all of it; at the surface, 1: none)
        private static Vector3 AcrossUnder(Vector3 f, Vector3 xHat, double sec)
        {
            float under = (float)(1 - sec);
            return under > 0 ? f - xHat * (Vector3.Dot(f, xHat) * under) : f;
        }

        // stock's water drag and angular drag (WaterDampingMode.Explicit: the parts' rigidbody values, taken off them) on
        // the hull as one body: its parts' mass-weighted coefficients, the linear one on the hull's CoM velocity, the
        // angular one on its turn about its CoM with its whole inertia there (each part: its own inertia and its mass at
        // its distance), so a hull of several parts is damped as the same hull in one part is
        private static void ApplyHullDamping(HullResult hull)
        {
            if (PartHydrodynamics.WaterDamping != PartHydrodynamics.WaterDampingMode.Explicit)
                return;
            double m = 0, kLin = 0, kAng = 0;
            Vector3 c = Vector3.zero, v = Vector3.zero, w = Vector3.zero;
            foreach (PartHydrodynamics hd in hull.Parts)
            {
                Rigidbody rb = hd.part.rb;
                if (rb == null || hd.DampDrag < 0)
                    continue;
                m += rb.mass;
                kLin += rb.mass * hd.DampDrag;
                kAng += rb.mass * hd.DampAngular;
                c += rb.worldCenterOfMass * rb.mass;
                v += rb.velocity * rb.mass;
                w += rb.angularVelocity * rb.mass;
            }
            if (m <= 0)
                return;
            float kMax = 0.5f / Math.Max(1e-4f, TimeWarp.fixedDeltaTime);
            float fm = (float)m;
            c /= fm;
            v /= fm;
            w /= fm;
            float lin = Math.Min((float)(kLin / m), kMax), ang = Math.Min((float)(kAng / m), kMax);
            foreach (PartHydrodynamics hd in hull.Parts)
            {
                Rigidbody rb = hd.part.rb;
                if (rb == null || hd.DampDrag < 0)
                    continue;
                Vector3 r = rb.worldCenterOfMass - c;
                Quaternion pr = rb.rotation * rb.inertiaTensorRotation;
                Vector3 own = pr * Vector3.Scale(Quaternion.Inverse(pr) * w, rb.inertiaTensor);
                hd.part.AddForce((Vector3d)(-(v * lin + Vector3.Cross(w, r) * ang) * rb.mass));
                hd.part.AddTorque((Vector3d)(-own * ang));
            }
        }

        // under the water (after Momentum, which sets each strip's normal, width, V and m_a): bow to stern, each strip's
        // own U d(m_a V) where it is, a shrinking section's times SubmergedRecovery, and crossflow drag on the flow
        // across the body (its SubLoad): half the difference of its V and its mirror's (the strip on the body's other
        // side, the top's for the bottom's, the port's for the starboard's: the body's own taper moves both alike, the
        // flow across it them oppositely; a tapering end's V is no crossflow). Returns the damping these forces put on
        // the vessel (N s/m). A closing section's recovery (its load pushing a face that moves away from the water) gives
        // back no more than the line took ahead of it that step (in steady flow under the water, the nose's: d'Alembert,
        // less SubmergedRecovery's loss): with the bow planing (the bottom's planing strips carry it, not this) and the
        // tail under, a ditching plane's tail cone took 200 kN of thrust and lift from it rising out, 2 MJ in a bounce
        private static double MomentumSubmerged(Strip[] ss, Strip[] mirror, int nStrips, double rho, double U, float dx, double[] sec)
        {
            double maPrevV = 0, maPrev = 0, maMax = 0, crossflow = 0;
            for (int k = nStrips - 1; k >= 0; k--)
            {
                ref Strip s = ref ss[k];
                s.SubLoad = s.SubCrossflow = 0;
                if (s.Planform <= 0)
                {
                    maPrevV = maPrev = 0;
                    continue;
                }
                double maV = s.Ma * s.V;
                double jump = U * (maV - maPrevV);
                if (s.Ma < maPrev)
                    jump *= PartHydrodynamics.SubmergedRecovery;
                maPrevV = maV;
                maPrev = s.Ma;
                maMax = Math.Max(maMax, s.Ma);
                double vc = mirror[k].Planform > 0 ? (s.V - mirror[k].V) / 2 : s.V;
                double cd = PartHydrodynamics.SubmergedCrossflowDrag;
                double fcf = 0.5 * cd * rho * s.Width * dx * vc * Math.Abs(vc);
                crossflow += cd * rho * s.Width * dx * Math.Abs(vc);
                s.SubCrossflow = fcf;
                s.SubLoad = jump + fcf;
            }
            // (each strip's power as applied: its load times its speed into the water, on its share under the surface)
            double taken = 0, given = 0;
            for (int k = 0; k < nStrips; k++)
            {
                double p = ss[k].Planform > 0 ? ss[k].SubLoad * ss[k].V * (1 - sec[k]) : 0;
                if (p > 0)
                    taken += p;
                else
                    given -= p;
            }
            if (given > taken)
            {
                double keep = taken / given;
                for (int k = 0; k < nStrips; k++)
                    if (ss[k].Planform > 0 && ss[k].SubLoad * ss[k].V < 0)
                    {
                        ss[k].SubLoad *= keep;
                        ss[k].SubCrossflow *= keep;
                    }
            }
            return U * maMax + crossflow;
        }

        // bow (largest x) to stern: each strip's momentum jump U d(m_a V) and crossflow drag (its Load), a dry strip ending
        // a wetted run (the flow leaves the bottom), a section well below the run's peak m_a V in the separated wake;
        // then each jump spread aft over the rest of its wetted run with the flat-plate loading. Returns the damping
        // these forces put on the vessel (N s/m), for the explicit step's limiter
        private static double Momentum(Strip[] ss, int nStrips, double ka, double rho, double U, float dx, float[] top, float[] bottom,
                                       Vector3 xHat, HullResult hull, float xMin, double wettedLength, double g)
        {
            // the first wake's line, lagged: the water reaching the afterbody left the step the time it takes to run along
            // the hull ago (and the strips' binning moves where a run ends by a strip from step to step)
            double now = Planetarium.GetUniversalTime(), dtWake = now - hull.WakeTime;
            double lag = 1 - Math.Exp(-Math.Max(0, dtWake) / Math.Max(0.02, wettedLength / Math.Max(1, U)));
            bool firstWake = true, wakeSeen = false;
            // (each jump's steady share: from the speed along the flow alone, V's U n.x)
            double maPrevV = 0, maVPeak = 0, stiffness = 0, maPrevVs = 0, maPrevWakeS = 0;
            // the run on the bottom (its first strip; -1: none) and, once the flow has left it, its wake: from the strip it
            // left (its deepest point's depth there), falling aft at a slope
            int runStart = -1, wakeFrom = -1;
            float wakeDepth = 0, wakeSlope = 0;
            double maPrevWake = 0;
            // (the crossflow drag's share by the hull's shape: CrossflowRoundShare on a round one, all of it on a long one)
            Sections(ss, nStrips, ka);
            double bMax = 0;
            for (int k = 0; k < nStrips; k++)
                if (ss[k].Planform > 0)
                    bMax = Math.Max(bMax, ss[k].Width);
            double relief = PartHydrodynamics.LongRelief(wettedLength, bMax);
            double cdShape = PartHydrodynamics.CrossflowRoundShare + (1 - PartHydrodynamics.CrossflowRoundShare) * relief;
            double cdIn = PartHydrodynamics.CrossflowDragIn * cdShape, cdOut = PartHydrodynamics.CrossflowDragOut * cdShape;
            // (the round share's taper by the strip's speed; the stiffness keeps the untapered slope, its bound)
            double taperRound = 1 - relief, wt2 = PartHydrodynamics.CrossflowTaperCv * PartHydrodynamics.CrossflowTaperCv * g * bMax;
            double Taper(double v) => taperRound > 0 && wt2 > 0 ? 1 - taperRound * wt2 / (v * v + wt2) : 1;
            for (int k = nStrips - 1; k >= 0; k--)
            {
                ref Strip s = ref ss[k];
                s.WakeDepth = -1;
                if (s.Planform <= 0)
                {
                    maPrevV = maVPeak = maPrevVs = 0;
                    runStart = wakeFrom = -1;
                    continue;
                }
                // (its section: Sections above)
                double ma = s.Ma;
                double maV = ma * s.V;
                maVPeak = Math.Max(maVPeak, maV);
                s.Separated = maVPeak > 0 && maV < (1 - PartHydrodynamics.SeparationDrop) * maVPeak;
                if (!s.Separated)
                {
                    if (runStart < 0 || wakeFrom >= 0)
                        runStart = k;
                    wakeFrom = -1;
                }
                else if (wakeFrom < 0 && runStart > k + 1)
                {
                    // the flow leaves the run at the strip ahead: its wake starts at that strip's deepest point, falling
                    // at WakeSlope of the run's keel slope (its deepest points' fall along it)
                    wakeFrom = k + 1;
                    wakeDepth = bottom[k + 1];
                    wakeSlope = (float)(PartHydrodynamics.WakeSlope *
                                        Math.Max(0, (bottom[k + 1] - bottom[runStart]) / ((runStart - k - 1) * dx)));
                    maPrevWake = maPrevWakeS = 0;
                    if (firstWake)
                    {
                        firstWake = false;
                        wakeSeen = true;
                        double x = xMin + (k + 1.5) * dx;
                        if (double.IsNaN(hull.WakeX) || !(dtWake > 0 && dtWake < 0.5))
                        {
                            hull.WakeX = x;
                            hull.WakeD = wakeDepth;
                            hull.WakeS = wakeSlope;
                        }
                        else
                        {
                            hull.WakeX += (x - hull.WakeX) * lag;
                            hull.WakeD += (wakeDepth - hull.WakeD) * lag;
                            hull.WakeS += (wakeSlope - hull.WakeS) * lag;
                        }
                        hull.WakeTime = now;
                        // the line from the lagged origin, in the strips' terms
                        wakeFrom = k + 1;
                        wakeDepth = (float)(hull.WakeD + (hull.WakeX - (xMin + (k + 1.5) * dx)) * hull.WakeS);
                        wakeSlope = (float)hull.WakeS;
                    }
                }
                double vSteady = U * Vector3.Dot(xHat, s.Normal);
                if (s.Separated && wakeFrom >= 0)
                {
                    float zw = wakeDepth + (wakeFrom - k) * dx * wakeSlope;
                    s.WakeDepth = Math.Max(0, zw);
                    // reaching below the wake: wetted again by its water, which falls at the wake's slope; as much of the
                    // section as is below the line (its wetted width that share, its added mass the square)
                    float reach = Mathf.Clamp01((bottom[k] - zw) / Math.Max(1e-3f, bottom[k] - top[k]));
                    double vRel = s.V - U * wakeSlope;
                    if (reach > 0 && vRel > 0)
                    {
                        s.Separated = false;
                        double maW = ma * reach * reach;
                        s.Jump = U * (maW * vRel - maPrevWake);
                        maPrevWake = maW * vRel;
                        double vRelS = Math.Max(0, vSteady - U * wakeSlope);
                        s.JumpSteady = U * (maW * vRelS - maPrevWakeS);
                        maPrevWakeS = maW * vRelS;
                        stiffness = Math.Max(stiffness, U * maW);
                        double fw = 0.5 * cdIn * Taper(vRel) * rho * s.Width * reach * dx * vRel * vRel;
                        stiffness += cdIn * rho * s.Width * reach * dx * vRel;
                        s.Load = s.Crossflow = fw;
                        continue;
                    }
                    maPrevWake = maPrevWakeS = 0;
                }
                if (s.Separated)
                {
                    // in the wake: friction and hydrostatics only, and a push into the water
                    if (s.V > 0)
                    {
                        double fin = 0.5 * cdIn * Taper(s.V) * rho * s.Width * dx * s.V * s.V;
                        stiffness += cdIn * rho * s.Width * dx * s.V;
                        s.Load = s.Crossflow = fin;
                    }
                    continue;
                }
                s.Jump = U * (maV - maPrevV);
                maPrevV = maV;
                s.JumpSteady = U * (ma * vSteady - maPrevVs);
                maPrevVs = ma * vSteady;
                stiffness = Math.Max(stiffness, U * ma);
                double cd = s.V > 0 ? cdIn : cdOut;
                double fcf = 0.5 * cd * Taper(s.V) * rho * s.Width * dx * s.V * Math.Abs(s.V);
                stiffness += cd * rho * s.Width * dx * Math.Abs(s.V);
                s.Load = s.Crossflow = fcf;
            }

            if (!wakeSeen)
                hull.WakeX = double.NaN;

            // each wetted run (from its spray root aft to where the flow leaves): each jump spread aft over the rest of the
            // run with the flat-plate loading, and (RunLoading) of the steady jumps the run's whole spread so from its spray
            // root instead
            double w = Math.Max(0, Math.Min(1, PartHydrodynamics.RunLoading));
            for (int k = nStrips - 1; k >= 0; k--)
            {
                if (ss[k].Planform <= 0 || ss[k].Separated || k + 1 < nStrips && ss[k + 1].Planform > 0 && !ss[k + 1].Separated)
                    continue;
                int end = k;
                while (end - 1 >= 0 && ss[end - 1].Planform > 0 && !ss[end - 1].Separated)
                    end--;
                // (the jumps from the hull's heave and pitch rate stay where they are: the water's damping)
                double total = 0;
                for (int i = k; i >= end; i--)
                {
                    total += ss[i].JumpSteady;
                    double jump = ss[i].Jump - w * ss[i].JumpSteady;
                    if (jump == 0)
                        continue;
                    int span = i - end + 1;
                    for (int j = i; j >= end; j--)
                    {
                        double x0 = (double)(i - j) / span, x1 = (double)(i - j + 1) / span;
                        ss[j].Load += jump * (PlateLoad(x1) - PlateLoad(x0)) / (Math.PI / 2);
                    }
                }
                if (w <= 0 || total == 0)
                    continue;
                int runSpan = k - end + 1;
                for (int j = k; j >= end; j--)
                {
                    double x0 = (double)(k - j) / runSpan, x1 = (double)(k - j + 1) / runSpan;
                    ss[j].Load += w * total * (PlateLoad(x1) - PlateLoad(x0)) / (Math.PI / 2);
                }
            }
            return stiffness;
        }

        // a wet strip's section: its normal, point, wetted width, velocity into the water and added mass
        private static void Section(ref Strip s, double ka)
        {
            s.Normal = s.NormalSum.normalized;
            s.Point = s.CentroidSum / (float)s.Planform;
            // wetted widths: the merged lateral spans (copies and inner faces overlap, separate hulls don't)
            MergeSpans(s.Spans, out double width, out double sumHalfWidth2);
            s.Width = width;
            s.V = Vector3.Dot(s.VelocitySum / (float)s.Planform, s.Normal);
            s.Ma = ka * sumHalfWidth2;
        }

        private static void Sections(Strip[] ss, int nStrips, double ka)
        {
            for (int k = 0; k < nStrips; k++)
                if (ss[k].Planform > 0)
                    Section(ref ss[k], ka);
        }

        private static void ResetStrip(ref Strip s)
        {
            List<Vector2> spans = s.Spans ?? new List<Vector2>();
            Share[] shares = s.Shares ?? new Share[2];
            spans.Clear();
            s = default;
            s.Spans = spans;
            s.Shares = shares;
        }

        // a facing piece of a strip (planform: its area projected on the water plane), and its part's share of it
        private static void AddPiece(ref Strip st, int part, double planform, Vector3 n, Vector3 centroid, Vector3 v, Vector2 span)
        {
            st.Planform += planform;
            st.NormalSum += n * (float)planform;
            st.CentroidSum += centroid * (float)planform;
            st.VelocitySum += v * (float)planform;
            ref Share sh = ref ShareOf(ref st, part);
            sh.Planform += planform;
            sh.CentroidSum += centroid * (float)planform;
            st.Spans.Add(span);
        }

        // a span shrunk about its middle to a share of it (a face part way into a strip)
        private static Vector2 Shrunk(Vector2 span, float share)
        {
            if (share >= 1)
                return span;
            float mid = (span.x + span.y) / 2, half = (span.y - span.x) / 2 * share;
            return new Vector2(mid - half, mid + half);
        }

        private static ref Share ShareOf(ref Strip s, int part)
        {
            for (int i = 0; i < s.ShareCount; i++)
                if (s.Shares[i].Part == part)
                    return ref s.Shares[i];
            if (s.ShareCount == s.Shares.Length)
                Array.Resize(ref s.Shares, s.Shares.Length * 2);
            s.Shares[s.ShareCount] = new Share { Part = part };
            return ref s.Shares[s.ShareCount++];
        }

        // total width of the union of spans, and the sum of each merged run's half-width squared (added mass per length)
        private static void MergeSpans(List<Vector2> spans, out double width, out double sumHalfWidth2)
        {
            width = sumHalfWidth2 = 0;
            if (spans.Count == 0)
                return;
            spans.Sort((a, b) => a.x.CompareTo(b.x));
            float lo = spans[0].x, hi = spans[0].y;
            for (int i = 1; i <= spans.Count; i++)
            {
                if (i < spans.Count && spans[i].x <= hi + 0.01f)
                {
                    hi = Math.Max(hi, spans[i].y);
                    continue;
                }
                double w = hi - lo;
                width += w;
                sumHalfWidth2 += w * w / 4;
                if (i < spans.Count)
                {
                    lo = spans[i].x;
                    hi = spans[i].y;
                }
            }
        }

        // integral of sqrt((1-x)/x) from 0 to x
        private static double PlateLoad(double x)
        {
            x = Math.Max(0, Math.Min(1, x));
            return Math.Sqrt(x * (1 - x)) + Math.Asin(Math.Sqrt(x));
        }

        private static void ClipSlab(List<Vector3> poly, List<Vector3> into, Vector3 origin, Vector3 axis, float lo, float hi)
        {
            // keep x >= lo, then x <= hi
            into.Clear();
            ClipPlane(poly, into, origin, axis, lo, 1);
            poly.Clear();
            poly.AddRange(into);
            into.Clear();
            ClipPlane(poly, into, origin, axis, hi, -1);
        }

        private static void ClipPlane(List<Vector3> poly, List<Vector3> into, Vector3 origin, Vector3 axis, float at, float sign)
        {
            int n = poly.Count;
            for (int i = 0; i < n; i++)
            {
                Vector3 p = poly[i], q = poly[(i + 1) % n];
                float dp = sign * (Vector3.Dot(p - origin, axis) - at), dq = sign * (Vector3.Dot(q - origin, axis) - at);
                if (dp >= 0)
                    into.Add(p);
                if (dp >= 0 != dq >= 0)
                    into.Add(Vector3.Lerp(p, q, dp / (dp - dq)));
            }
        }

        private static void PolygonAreaCentroid(List<Vector3> poly, Vector3 normal, out float area, out Vector3 centroid)
        {
            area = 0;
            centroid = Vector3.zero;
            Vector3 o = poly[0];
            for (int i = 1; i + 1 < poly.Count; i++)
            {
                float a = 0.5f * Vector3.Dot(Vector3.Cross(poly[i] - o, poly[i + 1] - o), normal);
                area += a;
                centroid += (o + poly[i] + poly[i + 1]) * (a / 3);
            }
            if (area > 1e-9f)
                centroid /= area;
            else
                area = 0;
        }
    }
}
