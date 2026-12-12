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
        // the share of each part's motion off the vessel's rigid motion taken away each step in the water (its joints'
        // damping, VesselHydrodynamics.VesselLoads: 0.2 slowed a panel ship's shaking apart, not stopped it)
        public static double JointDamping = 0.6;
        // the share of the water's pressure (the hydrostatic forces) put on the vessel's parts by their mass, as a rigid
        // body takes it, in place of each part's own (VesselHydrodynamics.VesselLoads; 0: each part its own, its joints
        // carrying the rest)
        public static double RigidLoads = 1.0;
        public static double StripLength = 0.25;
        // ... and no longer than this share of the hull's waterline beam (its last step's): a run's lift is its last
        // strip's m_a V, and a strip across a step averages the forebody's V with the afterbody's. NACA 11-A's 17 in tank
        // model on 0.25 m strips (3 on its forebody at C_V 4) rode 0.3 in too deep at 5 - 7 deg, C_V 3.5 - 4.5; at 0.05 m
        // within 0.1 in, converged by 0.035 m (MaxStrips)
        public static double StripBeams = 0.1;
        // the explicit step's limit: the share of the water's forces from the hull's heave and pitch (their damping) scaled
        // so it takes no more than this share of the hull's motion in a step (stiffness dt / mass); the steady lift, from
        // its speed alone, not. (Scaling all of it sank NACA 57-B-5's 114 kg model, counterweighted to its 4 kN load, at
        // 13 deg to 0.36 m at the step: 0.12 m unscaled)
        public static double LimiterShare = 0.5;
        public static double PlaningBuoyancy = 0.75;  // share of the hydrostatic force kept once planing (1: all of it)
        // the C_V (on the mean wetted beam) over which it fades to PlaningBuoyancy (from 1 to 3: TN 470's 11-A 0.3 in low
        // over its hump, with LowSpeedLiftFullCv 3)
        public static double PlaningBuoyancyStartCv = 1.5, PlaningBuoyancyFullCv = 3.5;
        // the planing run's load: each strip's momentum jump spread aft from its own station with the flat-plate loading
        // (0), or the run's whole jump spread so from its spray root (1), between. The whole run: TN 716's captive
        // moments on 57-B-5 put its zero-moment trims within 0.1 - 0.6 deg of FAR's this way at C_V 2.6 - 3.0, each jump
        // where it is 1.5 - 2 deg below. (A warped run's plate starts further aft: WarpLeadShare)
        public static double RunLoading = 1;
        // the run's whole spread (RunLoading) from where its steady jumps reach this share of their total, not its spray
        // root (0): 1/pi^2 puts a prismatic V's centre of pressure at Savitsky's (a quarter of the keel's and chines'
        // mean wetted length behind it, its spray root piled up pi/2, its jumps growing as the wetted width does)
        public static double RunLeadingShare = 0;
        // ... and on a warped run, its deadrise falling to its trailing edge, from where its jumps reach WarpLeadShare
        // of their total: the more as its forward fifth's tan(deadrise) is over its aftmost fifth's, from WarpFrom to
        // WarpFull times. A warped bottom's steep forward sections wet far ahead of where it planes as a plate, with
        // little lift: NSS C1 (14 deg at its transom, 35 deg 1.6 m ahead; its ratio 2.7 - 4.6) trims 1.5 - 2 deg high
        // and porpoises with its plate from its spray root, within 1 deg of its tank at 0.3. The NACA floats (25 - 34
        // deg on 25: up to 1.48) and the 11-A (~1.43) keep their spray roots, as TN 716's captive moments want. (Its
        // plate from where the deadrise came within a ratio of the trailing edge's instead, fixed on the hull, took its
        // centre of pressure's travel with trim away: NSS C1 porpoised)
        public static double WarpLeadShare = 0.3, WarpFrom = 1.5, WarpFull = 2.5;
        // near the transom (or a step, as its hollow ventilates: where a run's flow leaves the bottom into the air) the
        // bottom's pressure falls to the air's: the hydrostatic pressure's lift kept as tanh(TransomPressure d / (U sqrt(B / g)))
        // at d ahead of it, B the hull's beam (2D+t planing models' near-transom correction, Garme 2005, on the beam's
        // C_V), by the planing model's share (0: none). (At an unvented step, TN 470's 11-A rode 0.36 in deep below C_V
        // 2.5.) A hull's buoyancy aft lost, its bow trims up through its hump: NSS C1 without it ran 1 - 2 deg below its
        // tank at every speed
        public static double TransomPressure = 2.5;
        // ... once the flow clears it, from this transom Froude number U / sqrt(g T) to twice it (a slow hull's transom is
        // wet: a ditched airliner drifting at its rest had 8% of a part's buoyancy turned sideways by it; NSS C1 at 2.5
        // m/s is at 2.3)
        public static double TransomClearFn = 1;
        // ... over at most this many beams: past it the relief round a dry transom's edges spreads no further (its
        // length on U alone took a flat 2 m planing hull 0.5 - 0.9 deg above Savitsky's trim at 10 - 20 m/s; NSS C1 at
        // 2.5 m/s, 0.37 beams, needs all of it, its higher speeds ~0.6)
        public static double TransomMaxBeams = 0.55;
        // a section's m_a V this share below the run's peak: flow separated, unless the decline is smooth: nothing ahead of
        // it on the run has separated, its bottom receding from the flow by no more than SmoothRecedeDeg (the flow stays on
        // a bottom easing away: NSS C1's keel rises 1.35 deg to its transom, and below that trim at 2.5 m/s its run ended
        // ahead of it), as wide as the run's widest within the same share, its m_a V down from the strip ahead's by no
        // more than SmoothStripDrop of the run's peak (a bottom merely less steep aft, a warped hull's run with its
        // deadrise easing to the transom: NSS C1's m_a V 20% below its peak at its transom at 6.5 m/s, 4 - 12% a strip).
        // Its run then goes on to the transom, its falling m_a V no suction (its steady jumps none below zero). A step
        // (m_a V falling at once: the 57-B-5's by 59% a strip at C_V 5), a tapering tail (narrower) or a rising
        // afterbody (receding faster) separates, and behind it as before
        public static double SeparationDrop = 0.1, SmoothStripDrop = 0.3, SmoothRecedeDeg = 5;
        // a step, however its m_a V goes: a planing run's strip whose deepest point is above the line its flow leaves the
        // strip ahead along (WakeSlope of the run's keel slope) by more than this share of the run's widest wetted width
        // (and more than SmoothRecedeDeg over the strip: on long strips a bottom rising gently aft is no step) has the
        // flow off it. Behind the 57-B-5's step (0.85 in deep, its afterbody keel 7 deg) the widths
        // and V barely change: on strips a tenth of its beam no strip's m_a V fell the SeparationDrop, the forebody's
        // run went on over the afterbody, and free to trim it porpoised from C_V 4 (to 18 deg)
        public static double StepRise = 0.01;
        // the wake behind a run (where the flow leaves a step or a transom) falls aft from the run's deepest point there at
        // this share of the run's keel slope (below zero: rises): a bottom behind it reaching below that line is wetted
        // again by the wake's water (an afterbody at a trim past its own keel angle), and carries its pressure below the
        // line. The hollow behind a step closes, its centreline rising back to the surface within a few beams (Savitsky
        // and Morabito 2010; the wake on along the keel's line, the "linear wake", measured wrong). Falling at 0.25 the
        // 57-B-5's afterbody barely touched it: its trimming moment at C_V 3.6 fell 0.14 a degree from 9 to 13 deg (TN 716
        // Fig. 15b: ~0.4, zero near 11 deg), and free to trim it porpoised from C_V 3.5 about 14 deg (Fig. 4: 10.9)
        public static double WakeSlope = -0.25;
        // the share of the crossflow push from a strip's speed alone (its steady planing angle) kept on a bottom above a
        // wake's line, clear of the water (0: none, only its heave's and pitch's motion pushing into it)
        public static double WakeSteadyPush = 0;
        // whisker spray (Savitsky, DeLorme & Datla 2007): the thin sheet thrown forward of a planing run's stagnation line
        // (at alpha to the keel, tan alpha = pi tan(trim) / (2 tan(deadrise)), Wagner's pile-up) out to its reflection off
        // it (2 alpha), on the bottom out to the chines: area b^2 / (4 sin 2a cos beta) both sides, its water at the hull's
        // speed, ITTC friction at its length (b / 2) / sin 2a, cos 2a of that against the motion; none once 2a reaches 90
        // deg (a flat bottom's sheet is thrown ahead, clear of the hull). b the run's widest wetted strip, trim and
        // deadrise where the stagnation line meets the chine (the calm water's width there 2/pi of b). This scale on it
        // (NSS C1 in its tank: 7 - 11% of the resistance)
        public static double WhiskerSpray = 1;
        // the water piled up beside a planing bottom (Wagner: its wetted half-width pi/2 the calm water's on a V, the
        // water risen (pi/2 - 1) times the section's depth) wets the bottom up to that height, to the chines at most
        // (the faces facing down past FaceThreshold: not the sides). Its friction on that, this share of it (faded in
        // with the planing lift, LowSpeedLift's ramp, and with the planing model's share), and the whisker spray's
        // width the wetted width so. TN 470's 11-A at 3 deg (its chines dry) ran 0.57 - 0.73x its resistance on the calm
        // water's widths
        public static double PileUpWetting = 1;
        // the share of the friction taken off a bottom in a step's ventilated hollow (above its wake's line)
        public static double HollowDry = 1;
        // ... and of it before the step ventilates, behind it in the separated flow's dead water (its water carried along
        // with the hull, the wall's shear near none), this share, faded in with the planing lift (LowSpeedLift's ramp: below
        // it a deep float under a hull at the surface lost its friction, the C172's drag falling as it went deeper).
        // TN 470's 11-A at 5 deg ran 1.31 - 1.37x its resistance from C_V 1.5 to 3.2 with friction on its afterbody there
        // (0.24 of its 0.47 m2 of bottom at C_V 2); without, 1.26 - 1.28x at C_V 1.5 - 2, 1.04x over all its points
        // (geometric mean; 1.12x). The 57-B-5 free to trim 0.69 - 0.87x Fig. 4's from C_V 1.75 to 3 so (0.75 - 0.89x)
        public static double DeadWaterDry = 1;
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
        // until it ventilates, the water in the step's hollow is drawn below the level water's pressure (the flow leaving
        // the step carries it away faster than the air can reach it): on the hull behind a step this share of the flow's
        // dynamic pressure 1/2 rho U^2 is taken off the hydrostatic pressure, down to none (below the air's pressure the
        // hollow would draw air in), fading out from C_V StepSuctionFadeCv to StepSuctionEndCv on the hull's beam as air
        // reaches it, with the planing model's share. The afterbody's support goes and its suction trims the bow up, and
        // the step's face loses its push forward. TN 716's 57-B-5 without it trimmed 1 deg low from C_V 1.5 to 2 free to
        // trim (Fig. 4) and its captive moment's zero at C_V 2 was 6.4 deg (Fig. 15a: 7); with it within 0.5 deg of both,
        // its resistance there 0.77 - 0.78x Fig. 4 up to 0.83 - 0.89x. Faded from 2 to 3 it trimmed to 10.9 deg at C_V
        // 2.5 (Fig. 4: 8.2), the afterbody's support gone
        public static double StepSuction = 0.035, StepSuctionFadeCv = 1.75, StepSuctionEndCv = 2.5;
        // ... and only while the step's chines are deep under the water (the air reaches the hollow along them, under the
        // water piled up beside the run, until they are): none at a depth there of StepSuctionChineFrom of the step's
        // width, all of it from StepSuctionChine. TN 470's 11-A at C_Delta 0.221 runs with its chines at the step 0.04 -
        // 0.05 widths under up to its hump (with its suction 13 of 53 points off, up to 1.68x its resistance); the 57-B-5
        // at C_Delta 1.5 ~0.3
        public static double StepSuctionChineFrom = 0.08, StepSuctionChine = 0.2;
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
        // ... and a large part within MeshSimplifyLengthShare of its largest size or its vessel's, whichever is more,
        // where that is more (a ship: 27 mm on a 135 m hull 11 m deep; its 32,000 triangle Spine collider took 46 ms a
        // step within 3 mm; a hull built of pieces as the hull: in three, each within its own length's share, it had
        // three times the one-piece hull's triangles and cost), at most MeshSimplifyShare of its smallest still
        public static double MeshSimplifyLengthShare = 2e-4;
        // ... and a part still over MeshTriangleBudget triangles on until it is under, as far as MeshCoarseLengthShare
        // of its largest size or its vessel's and MeshCoarseShare of its smallest: a ship's hull, whose triangles are
        // most of the water model's cost (DTMB 5415's 151 m hull: 6600 within 33 mm, 7.2 ms a step; its tow drag the same
        // within 166 mm). A part under it keeps its detail: a ditching airliner's wings, gear and engines (1600 - 2700
        // triangles a gear leg) broke up differently simplified as coarsely
        // (0: no budget)
        public static double MeshTriangleBudget = 3000, MeshCoarseLengthShare = 1e-3, MeshCoarseShare = 0.01;
        // a part's mesh made again, its own faces as they were, once its vessel's size has grown or shrunk past this
        // factor since (its tolerances above go with it: a hull plate torn off a ship, a part docked to a station)
        public const double MeshVesselResize = 1.25;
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
        // the bottom failing (0: off): the pressure on a part's bottom, its most loaded strip's (BottomLocal: a panel fails
        // where it is loaded; the part's load over its wetted area instead, at least BottomAreaShare of its hull's, read
        // 30 - 43 kPa on a gear-up transport's fuselage under strips at 150 - 420, and its bottom never failed),
        // smoothed over BottomHoldSec, past its
        // strength (Pa): a hull's (HullGrade: a hull plate, FARWingAerodynamicModel.hullPlate or a thin plate, or a part
        // marked a boat's hull, FARAeroPartModule.hullPlate, or one its vessel floated on, FloatedOn) HullPlateStrength
        // (0: never), any other part's, an engine's
        // nacelle too, BottomStrength (a transport's fuselage: NASA TM X-2445's scale-strength model bottoms failed at
        // 12 - 17 psi, 83 - 117 kPa, in every gear-up ditching, and their open frames' drag shortened the runs).
        // Failed, it is open: BottomOpenShare of the wetted bottom whose own strips' pressure is past its strength (the most
        // of it at once while it is failed, at that area's centroid: the hole where the water broke it, not a share of the
        // whole part, which on a one-part fuselage tore ~9 m2 out of a 737's bottom and stopped it at 11 g) is torn, and
        // as much of that as is still in the water takes the flow in, the
        // water's momentum brought to the hull's speed its drag (rho U^2 over that area), the inflow filling it up to
        // FloodMax of its volume, its buoyancy going with it. BottomOpenShare is a model option
        // (FARDebugValues.bottomHoleShare, kept per save; BottomOpenShareDefault for a save without it): no source gives
        // it. The default is tuned on the KspTests' ditches (Ditch_GearAndEnginesDrag, gear up but its own case, bottoms at
        // 100 kPa) toward TM X-2445's damaged-bottom runs of about 7 fuselage lengths, 3 - 10 for every craft. In
        // fuselage lengths at 8 / 15 / 20%: the Stearwing gear down 9.2 / 7.3 / 5.9, gear up 9.3 / 7.0 / 6.5; a YF-12A at
        // 32 t, 62 m/s, 4 deg (its flat chined belly planes) 14.1 / 10.2 / 8.6; a 737-800 at 60 t, 66 m/s 6.1 / 4.3 /
        // 3.7; the Orbiter at 95 m/s 5.3 / 4.3 / 4.3 (12 - 17 g: most of its one-part bottom overloaded)
        public const double BottomOpenShareDefault = 0.2;
        // (the model options slider's and a save's range)
        public const double BottomOpenShareMax = 0.4;
        // a part the water tears off (FARAeroPartModule.TearOffByWater) and what it came off do not collide for this
        // long (s; 0: they may at once): hung back on its stretched joint, it lay in the wing it was on, and the physics
        // pushing the two apart took 2 - 7 m/s off an airliner in three steps (11 - 28 g) with no water on it
        public static double TearOffNoContactSec = 0.5;
        public static double BottomStrength = 100e3, HullPlateStrength = 0, BottomAreaShare = 0.2, BottomHoldSec = 0.1, BottomOpenShare = BottomOpenShareDefault;
        public static bool BottomLocal = true;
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
        // (ProfileLeeTicks: the lee rays cast, not the cache's hits; ProfileImpactTicks: the hull's axis, the radiation
        // damping and the impact, from the pieces made to their forces put on)
        public static long ProfileShadowBuilds, ProfileShadowTicks, ProfileShadowMaxTicks, ProfileLeeRays, ProfileLeeTicks,
            ProfilePieceTicks, ProfileImpactTicks;
        // DryFaces: its recomputes (the water's level or attitude moved), their time, the most in one step, the faces looked at,
        // and its rays: over each face's half (HemiDirs) and the open-surface tests' level rays
        public static long ProfileDryRuns, ProfileDryTicks, ProfileDryMaxTicks, ProfileDryFaces, ProfileDryHemiRays, ProfileDryOpenRays;
        // FAR's new meshes for a part found the same as before (EnsureMesh), nothing made again
        public static long ProfileMeshSame;
        // the hulls solved, the loads' spreading and the joints' damping (VesselHydrodynamics.VesselLoads), and FARVesselAero's whole step and its
        // water share (the parts' forces put on, the solve, crush, tearing off), and its steps with water
        public static long ProfileHulls, ProfileDampTicks, ProfileVesselTicks, ProfileVesselWaterTicks, ProfileVesselSteps, ProfilePrewarmTicks;
        // the step's time by section (Stopwatch ticks), lap to lap: ProfileSectionNames[i]'s in ProfileSectionTicks[i]
        public const int SecPrepare = 0, SecGatherVerts = 1, SecGatherShadowDry = 2, SecGatherContacts = 3, SecGatherClip = 4, SecGroup = 5,
                         SecHullSetup = 6, SecHullMomentum = 7, SecHullLoads = 8, SecHullRest = 9, SecHullDamping = 10, SecHullPiecesImpact = 11,
                         SecVesselLoads = 12;
        public static readonly string[] ProfileSectionNames =
            { "prepare", "gather verts", "gather shadow+dry", "gather contacts", "gather clip", "group", "hull setup", "hull momentum", "hull loads",
              "hull rest", "hull damping", "hull pieces+impact", "vessel loads" };
        public static readonly long[] ProfileSectionTicks = new long[ProfileSectionNames.Length];
        internal static long Lap(int section, long since)
        {
            long now = Stopwatch.GetTimestamp();
            ProfileSectionTicks[section] += now - since;
            return now;
        }
        public static void ResetProfile()
        {
            ProfileGatherTicks = ProfileSolveTicks = ProfileContactTicks = ProfileMeshTicks =
                ProfileSteps = ProfileTrianglesTested = ProfilePolygons = ProfileContactPairs =
                    ProfileShadowBuilds = ProfileShadowTicks = ProfileShadowMaxTicks = ProfileLeeRays = ProfileLeeTicks =
                        ProfilePieceTicks = ProfileImpactTicks =
                            ProfileDryRuns = ProfileDryTicks = ProfileDryMaxTicks = ProfileDryFaces = ProfileDryHemiRays = ProfileDryOpenRays =
                                ProfileMeshSame = ProfileHulls = ProfileDampTicks = ProfileVesselTicks = ProfileVesselWaterTicks = ProfileVesselSteps = ProfilePrewarmTicks = 0;
            Array.Clear(ProfileSectionTicks, 0, ProfileSectionTicks.Length);
        }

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
            int count = meshes.Count;
            if (poses == null || poses.Length != 2 * count)
                return true;
            const float move2 = MeshPoseMove * MeshPoseMove;
            for (int i = 0; i < count; i++)
            {
                GeometryMesh m = meshes[i];
                bool now = m != null && m.valid && m.gameObjectActiveInHierarchy && m.MeshLocalVerts != null;
                if (now != shown[i])
                    return true;
                if (!now)
                    continue;
                // (its origin, meshLocalToPart's column 3, and its bounds' centre through it, in plain floats)
                ref Matrix4x4 t = ref m.meshLocalToPart;
                ref Vector3 was = ref poses[2 * i];
                float dx = t.m03 - was.x, dy = t.m13 - was.y, dz = t.m23 - was.z;
                if (dx * dx + dy * dy + dz * dz > move2)
                    return true;
                Vector3 c = m.meshLocalBounds.center;
                was = ref poses[2 * i + 1];
                dx = t.m00 * c.x + t.m01 * c.y + t.m02 * c.z + t.m03 - was.x;
                dy = t.m10 * c.x + t.m11 * c.y + t.m12 * c.z + t.m13 - was.y;
                dz = t.m20 * c.x + t.m21 * c.y + t.m22 * c.z + t.m23 - was.z;
                if (dx * dx + dy * dy + dz * dz > move2)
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
        // (StepBuffer: emptied each step without zeroing what it held)
        internal readonly StepBuffer<Vector3> PolyVerts = new StepBuffer<Vector3>();
        internal readonly StepBuffer<int> PolyCounts = new StepBuffer<int>();
        internal readonly StepBuffer<Vector3> PolyNormals = new StepBuffer<Vector3>();
        internal readonly StepBuffer<int> PolyTris = new StepBuffer<int>();   // each polygon's triangle (its index in the mesh)
        // the bottom just above the water, up to the height a planing section's water piles up to at the part's deepest
        // ((pi/2 - 1) times its depth): its faces facing down past FaceThreshold, cut to that band (world vertices, counts)
        internal readonly StepBuffer<Vector3> RimVerts = new StepBuffer<Vector3>();
        internal readonly StepBuffer<int> RimCounts = new StepBuffer<int>();
        private readonly float[] rimX = new float[8], rimY = new float[8], rimZ = new float[8], rimD = new float[8],
                                 rimX2 = new float[12], rimY2 = new float[12], rimZ2 = new float[12], rimD2 = new float[12];
        // the lee cache: per (triangle, strip), the flow's direction (part space) it was cast for, the refresh period it
        // was cast in, and whether the face was in the lee then
        private readonly Dictionary<int, (Vector3 dir, int period, bool lee)> leeCache = new Dictionary<int, (Vector3, int, bool)>();
        private int gatherCount;
        // each wet fan triangle's hydrostatic force and moment about the part's CoM, and its centroid
        internal readonly StepBuffer<Vector3> HsForces = new StepBuffer<Vector3>(), HsTorques = new StepBuffer<Vector3>(),
                                              HsPoints = new StepBuffer<Vector3>();
        // (each hydrostatic piece's mean pressure, Pa: the step's suction takes off at most this)
        internal readonly StepBuffer<float> HsPressures = new StepBuffer<float>();
        internal Vector3 HsForceSum, HsTorqueSum;   // (their sums, in their order)
        private readonly float[] clipX = new float[8], clipY = new float[8], clipZ = new float[8], clipD = new float[8];   // (Gather's wet piece: its vertices and depths)
        internal double Gravity;
        internal Vector3 Origin;
        internal float OriginDepth;   // Origin's depth below the water (m)
        // a FAR wing part: a foil, FAR's wing model gives it its water forces (its buoyancy only here); a hull plate
        // (FARWingAerodynamicModel.hullPlate) is no foil, its water this model's as any hull part's. Any other part
        // whose mesh is a thin plate (its thinnest extent under HullPlateThinShare of its largest: a BDArmory armour
        // panel, a structural panel) is a hull plate too: a skin of them holds the air inside it (its inner faces dry
        // against the vessel's meshes, DryFaces), where each plate on its own was a closed slab buoyed by its own few
        // litres (a 6,500 t ship of armour panels took a third of its weight at 4.5 m and sank)
        private readonly ferram4.FARWingAerodynamicModel wingModel;
        internal bool Foil => wingModel != null && !wingModel.IsHullPlate;
        internal bool IsHullPlate => wingModel != null ? wingModel.IsHullPlate : thinPlate && FARDebugValues.hydrodynamics;
        public static double HullPlateThinShare = 0.1;
        private bool thinPlate;

        // the thin plate test on a part's FAR meshes as gathered (part space, before simplifying): in flight on the
        // meshes BuildMesh takes, in the editor on the same meshes gathered alike (IsThinPlate: FARAeroPartModule's hull
        // plate toggle hidden on a thin plate, a hull plate already)
        private static bool ThinPlate(List<Vector3> partVerts)
        {
            if (partVerts.Count == 0)
                return false;
            var b = new Bounds(partVerts[0], Vector3.zero);
            foreach (Vector3 w in partVerts)
                b.Encapsulate(w);
            Vector3 e = b.size;
            float big = Mathf.Max(e.x, Mathf.Max(e.y, e.z)), thin = Mathf.Min(e.x, Mathf.Min(e.y, e.z));
            return big > 0 && thin < HullPlateThinShare * big;
        }

        /// <summary>Whether a part's FAR meshes as they are now are a thin plate's, as the water model in flight finds
        /// it (false with none yet). Any scene: the editor's hull plate toggle asks it.</summary>
        internal static bool IsThinPlate(Part part)
        {
            GeometryPartModule g = part.GetComponent<GeometryPartModule>();
            List<GeometryMesh> meshes = g != null ? g.meshDataList : null;
            if (meshes == null || meshes.Count == 0)
                return false;
            var verts = new List<Vector3>();
            var t = new List<int>();
            FarMeshes(meshes, (name, mv, mt, toPart) => AddMesh(mv, mt, toPart, verts, t), new System.Text.StringBuilder());
            return ThinPlate(verts);
        }

        // an air-breathing engine's intake (0: none): IntakeOpenShare of its nacelle's frontal area (the mesh's two
        // extents across its thrust axis, the smaller its diameter) is open to the water at its front, failed bottom or
        // not: the water it meets is brought to the engine's speed, its drag rho U^2 over that area, and fills it. A big
        // turbofan's 2 - 3 m2 at 60 m/s is several MN, more than any mount holds (FARAeroPartModule.WaterBreakLimit)
        public static double IntakeOpenShare = 0.6;

        /// <summary>
        /// Its intake, if it is an air-breathing engine: its open area (m2), its centre (world) and the way it faces
        /// (world, against the exhaust).
        /// </summary>
        internal bool Intake(out Vector3 facing, out Vector3 centre, out double area)
        {
            facing = centre = Vector3.zero;
            area = 0;
            if (IntakeOpenShare <= 0 || localBounds.size.sqrMagnitude <= 0)
                return false;
            Vector3 exhaust = Vector3.zero;
            bool air = false;
            foreach (PartModule m in part.Modules)
                if (m is ModuleEngines e)
                {
                    if (e.propellants != null)
                        foreach (Propellant p in e.propellants)
                            air |= p != null && p.name != null && p.name.Contains("Intake");
                    if (e.thrustTransforms != null)
                        foreach (Transform t in e.thrustTransforms)
                            if (t != null)
                                exhaust += t.forward;
                }
            if (!air || exhaust.sqrMagnitude < 1e-6f)
                return false;
            Transform pt = part.partTransform;
            Vector3 ax = pt.InverseTransformDirection(exhaust.normalized);
            float axX = Math.Abs(ax.x), axY = Math.Abs(ax.y), axZ = Math.Abs(ax.z);
            int k = axX >= axY && axX >= axZ ? 0 : axY >= axZ ? 1 : 2;
            Vector3 size = localBounds.size, ek = Vector3.zero, e1 = Vector3.zero, e2 = Vector3.zero;
            ek[k] = ax[k] >= 0 ? 1 : -1;
            e1[(k + 1) % 3] = size[(k + 1) % 3];
            e2[(k + 2) % 3] = size[(k + 2) % 3];
            double d = Math.Min(pt.TransformVector(e1).magnitude, pt.TransformVector(e2).magnitude);
            area = IntakeOpenShare * Math.PI / 4 * d * d;
            facing = -pt.TransformDirection(ek).normalized;
            centre = pt.TransformPoint(localBounds.center - ek * (size[k] / 2));
            return area > 0;
        }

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
        // and its planform then (m2: its strips' bottoms, as far as each is at the surface)
        internal double EntryMa, EntryPlan, EntryTime = double.NaN;
        public Vector3 LastHydrostaticTorque;   // kN m, about the part's CoM (the closed mesh's pressure)
        public Vector3 LastTorque;              // kN m, LastForce's about the part's CoM
        public double LastWettedArea, LastPlanform, LastWettedLength, LastLimiter = 1;
        public int LastStrips;
        // the bottom pressure the hull model put on it last step (Pa, tests): the highest of its strips' (each one's load
        // over its wetted width times its length: the strip's mean) and of its faces' impact (stagnation) pressure
        public double LastStripPressure, LastImpactPressure;
        // the bottom failing (BottomStrength): its water pressure smoothed over BottomHoldSec (Pa); whether it has failed,
        // its open area and the water in it are State's (saved with the part)
        public double HeldPressure;
        // what outlives a flight (its bottom's failure, FloatedOn): its FARAeroPartModule's, read and written here directly
        internal readonly HydroState State;
        // (where its bottom is open: the torn area's centroid, part space; HoleSet false: none yet, its wet centroid)
        internal Vector3 HoleAt;
        internal bool HoleSet;

        // (no load on its bottom, out of the water or none of its bottom wet: what it held let go as it built up)
        internal void DecayHeldPressure() =>
            HeldPressure -= HeldPressure * Math.Min(1, TimeWarp.fixedDeltaTime / Math.Max(1e-3, BottomHoldSec));
        public Vector3 LastScoopForce;
        /// <summary>The hull this part was part of in the last step (null: dry).</summary>
        public HullResult Hull { get; internal set; }
        /// <summary>The hull this part was last part of, kept through the next step's start (Hull is cleared at it, and
        /// another part's FixedUpdate, a foil's, may run before or after the step's solve); null once it is dry.</summary>
        internal HullResult LastHull { get; set; }
        /// <summary>The waterline beam of the hull this part was in last step (m, 0: none): the next step's strip length
        /// (the hulls are pooled by index, theirs may be another hull's).</summary>
        internal double LastWlBeam;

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
                else if (m is FARAeroPartModule a)
                    aeroModule = a;
            // (its bottom as saved: failed, open, the water in it; whether it was floated on)
            State = aeroModule != null ? aeroModule.waterState : new HydroState();
        }

        private readonly FARAeroPartModule aeroModule;

        /// <summary>
        /// Its bottom a hull's (HullPlateStrength, not BottomStrength): a hull plate, a part marked a boat's hull
        /// (FARAeroPartModule.hullPlate), or a part its vessel has floated on (FloatedOn)
        /// </summary>
        internal bool HullGrade => IsHullPlate || State.FloatedOn || aeroModule != null && aeroModule.hullPlate && FARDebugValues.hydrodynamics;

        // a part wet while its vessel moved slower than FloatedOnSpeed (m/s) is one it floats on, a boat's hull or a float,
        // built for the water (HullGrade) from then on, and saved so (State.FloatedOn): a planing
        // bottom's strip at its spray root reads ~q, past a fuselage's BottomStrength above ~14 m/s, and TN 470's 11-A
        // models and a C172's floats holed themselves in their runs. A ditching plane's fuselage meets the water at speed,
        // and so does a float that first meets it landing (a floatplane off a runway): nothing tells the two apart, so
        // such a float is marked a hull in the editor (FARAeroPartModule.hullPlate, "Water: hull plate")
        public static double FloatedOnSpeed = 3;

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

        // the part's geometry module, looked up once (again if it is gone)
        private GeometryPartModule geometry;

        private List<GeometryMesh> CurrentMeshes()
        {
            if (geometry == null)
                geometry = part.GetComponent<GeometryPartModule>();
            return geometry != null ? geometry.meshDataList : null;
        }

        private bool EnsureMesh()
        {
            List<GeometryMesh> meshes = CurrentMeshes();
            if (meshes == null || meshes.Count == 0)
                return false;
            bool resized = VesselResized();
            if (!resized && MeshesCurrent(meshes))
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
                if (!resized && SameMesh(c.Verts, c.Tris))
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
            public bool Closes, ThinPlate;
            public Vector3 Leak;
            public string Log;
            // made ahead too (Prewarm): its own BVH and its dry candidates with their rays' reaches (null: not)
            public TriangleBvh Bvh;
            public sbyte[] DryState;
            public float[] DryReach;
            public bool DryNone;
            public long Ticks;
            public double VesselSize;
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
            var b = new MeshBuild { Source = c.Source, Poses = c.Poses, Shown = c.Shown, RawVerts = verts.ToArray(), RawTris = t.ToArray(),
                                    ThinPlate = ThinPlate(verts) };
            int unsimplified = t.Count / 3;
            if (MeshSimplifyTolerance > 0 && unsimplified >= MeshSimplifyMinTriangles && verts.Count > 0)
            {
                var b0 = new Bounds(verts[0], Vector3.zero);
                foreach (Vector3 w in verts)
                    b0.Encapsulate(w);
                double smallest = Math.Min(b0.size.x, Math.Min(b0.size.y, b0.size.z));
                double largest = Math.Max(b0.size.x, Math.Max(b0.size.y, b0.size.z)), vesselSize = c.VesselSize;
                double tol = Math.Min(Math.Max(MeshSimplifyTolerance, MeshSimplifyLengthShare * Math.Max(largest, vesselSize)), MeshSimplifyShare * smallest);
                double bulk = Math.Pow(Math.Max(b0.size.x, 1e-3) * Math.Max(b0.size.y, 1e-3) * Math.Max(b0.size.z, 1e-3), 1 / 3.0);
                if (bulk < SmallPartShare * vesselSize)
                    tol = Math.Max(tol, Math.Min(Math.Min(SmallPartVesselShare * vesselSize, SmallPartOwnShare * largest),
                                                 SmallPartThinShare * smallest));
                double coarse = Math.Min(MeshCoarseLengthShare * Math.Max(largest, vesselSize), MeshCoarseShare * smallest);
                int budget = (int)Math.Max(0, Math.Min(int.MaxValue, MeshTriangleBudget));
                if (MeshSimplifier.Simplify(verts, t, tol, budget, coarse, out double reached) > 0)
                    log.Append($"; simplified from {unsimplified} within {tol * 1000:F1} mm" +
                               (reached > tol ? $", to its budget within {reached * 1000:F1} mm (at most {coarse * 1000:F1})" : "") +
                               $" (size {largest:F2} m, bulk {bulk:F2} m, vessel {vesselSize:F1} m)");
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
            b.VesselSize = c.VesselSize;
            b.Ticks = Stopwatch.GetTimestamp() - t0;
            return b;
        }

        // BuildMesh's mesh as the part's (on the main thread): everything made of the old one made again as it is
        // next needed, but what came made with it
        private void InstallMesh(MeshBuild b)
        {
            meshVesselSize = b.VesselSize;
            rawVerts = b.RawVerts;
            rawTris = b.RawTris;
            capStart = b.CapStart;
            CapArea = b.CapArea;
            MeshVolume = b.Volume;
            localBounds = b.Bounds;
            thinPlate = b.ThinPlate;
            meshCloses = b.Closes;
            leakArea = b.Leak;
            OpenShare = b.OpenShare;
            if (!OwnsBuoyancy)
                RestoreStockBuoyancy();
            FARLogger.Info($"Hydrodynamics of {part.partInfo?.name}: {b.Tris.Length / 3} triangles from FAR's meshes{b.Log}; " +
                           $"volume {b.Volume:F3} m3, open {OpenShare:F4} of its area: " +
                           (meshCloses ? "buoyancy from its pressure" : "stock buoyancy") +
                           (wingModel == null && thinPlate ? "; a thin plate: a hull plate" : "") +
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

        // the vessel's size the mesh was simplified for (m; 0: none known), and whether the vessel has outgrown it either
        // way (MeshVesselResize)
        private double meshVesselSize;

        private bool VesselResized()
        {
            if (meshVesselSize <= 0)
                return false;
            double now = VesselSize();
            return now > 0 && (now > MeshVesselResize * meshVesselSize || now * MeshVesselResize < meshVesselSize);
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
        /// Whether a face's point (world: its centroid, 2 mm off it along its normal n) is in the lee of this part's or
        /// its neighbours' bodies along a direction (world: upstream, the way the face moves through the water): a ray
        /// from it that way meets them.
        /// Kept per (triangle, strip) (LeeRefreshSteps, LeeRefreshTurn); cast reports whether a ray went out.
        /// </summary>
        internal bool LeeCached(int tri, int strip, in Vector3 centroid, in Vector3 n, in Vector3 dir)
        {
            if (shadowBvh == null)
                return false;
            // (the direction in the part's space, a unit, as Vector3's normalized has it; in plain floats)
            float dx = lee00 * dir.x + lee01 * dir.y + lee02 * dir.z;
            float dy = lee10 * dir.x + lee11 * dir.y + lee12 * dir.z;
            float dz = lee20 * dir.x + lee21 * dir.y + lee22 * dir.z;
            float mag = (float)Math.Sqrt(dx * dx + dy * dy + dz * dz);
            if (mag > 1e-5f)
            {
                dx /= mag;
                dy /= mag;
                dz /= mag;
            }
            else
                dx = dy = dz = 0;
            int key = tri * 64 + strip;
            // (each entry's period offset by its key: the casts spread over the steps, not all in one)
            int period = (gatherCount + (key & 0x7fffffff) % LeeRefreshSteps) / LeeRefreshSteps;
            if (leeCache.TryGetValue(key, out var e) && e.period == period && e.dir.x * dx + e.dir.y * dy + e.dir.z * dz > LeeRefreshTurn)
                return e.lee;
            long t0 = Stopwatch.GetTimestamp();
            float px = centroid.x + n.x * 0.002f, py = centroid.y + n.y * 0.002f, pz = centroid.z + n.z * 0.002f;
            ref Matrix4x4 w = ref leeWorldToLocal;
            var o = new Vector3(w.m00 * px + w.m01 * py + w.m02 * pz + w.m03, w.m10 * px + w.m11 * py + w.m12 * pz + w.m13,
                                w.m20 * px + w.m21 * py + w.m22 * pz + w.m23);
            var d = new Vector3(dx, dy, dz);
            bool lee = shadowBvh.AnyHit(o, d, -1);
            leeCache[key] = (d, period, lee);
            ProfileLeeTicks += Stopwatch.GetTimestamp() - t0;
            ProfileLeeRays++;
            return lee;
        }

        // the part's world-to-local rotation (as a matrix: what its inverse rotation times a vector works out to) and
        // matrix for this step's lee rays (once a step, not once a face); and the
        // cache pruned of its stale entries once it holds many times the faces it could (its keys follow the strips,
        // which move with the wetted length)
        private float lee00 = 1, lee01, lee02, lee10, lee11 = 1, lee12, lee20, lee21, lee22 = 1;
        private Matrix4x4 leeWorldToLocal = Matrix4x4.identity;
        private readonly List<int> leeStale = new List<int>();

        internal void LeeFrame()
        {
            Transform tf = part.partTransform;
            Quaternion q = Quaternion.Inverse(tf.rotation);
            float x2 = q.x * 2, y2 = q.y * 2, z2 = q.z * 2;
            float xx = q.x * x2, yy = q.y * y2, zz = q.z * z2, xy = q.x * y2, xz = q.x * z2, yz = q.y * z2;
            float wx = q.w * x2, wy = q.w * y2, wz = q.w * z2;
            lee00 = 1 - (yy + zz);
            lee01 = xy - wz;
            lee02 = xz + wy;
            lee10 = xy + wz;
            lee11 = 1 - (xx + zz);
            lee12 = yz - wx;
            lee20 = xz - wy;
            lee21 = yz + wx;
            lee22 = 1 - (xx + yy);
            leeWorldToLocal = tf.worldToLocalMatrix;
            if (leeCache.Count <= Math.Max(leePruneAt, 4 * Math.Max(256, capStart)))
                return;
            leeStale.Clear();
            foreach (var kv in leeCache)
                if (kv.Value.period != (gatherCount + (kv.Key & 0x7fffffff) % LeeRefreshSteps) / LeeRefreshSteps)
                    leeStale.Add(kv.Key);
            foreach (int key in leeStale)
                leeCache.Remove(key);
            leePruneAt = 2 * leeCache.Count;   // (all still current: not looked through again till it doubles)
        }
        private int leePruneAt;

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
        private sbyte[] dryState;   // a face: 0 not looked at yet this mesh, 1 a candidate, 2 a sealed one, -1 not one
        private bool dryNone;       // every face looked at, none a candidate
        // a hull plate's faces every ray of which meets the vessel's meshes (sealed: a closed hull's inside) are dry at
        // any level and attitude: no recompute looks at them again. A part all of whose candidates are sealed has its
        // dryness fixed till its meshes are built again (dryFixed, for dryFixedKey's mesh): the level and attitude
        // moving change nothing (a 629-part hull of armour plates recomputed 38 parts a step, 91 ms of its 112)
        private float[] dryFixed;
        private long dryFixedKey = long.MinValue;
        private int jobOpen;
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
        // (f: scratch, 4)
        private static void Simplex(float[] g, int[,] at, int[] order, float[] f)
        {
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

        // (this step's grid place and simplex, DryFaces' scratch; kept ones are copied out)
        private readonly float[] gridPlace = new float[4], dryW = new float[5], dryFrac = new float[4];
        private readonly int[,] stepAt = new int[5, 4];
        private readonly int[] stepOrder = new int[4];

        private float[] GridPlace(float level, Vector3 up, float turn)
        {
            gridPlace[0] = level / DryLevelStep;
            gridPlace[1] = up.x / turn;
            gridPlace[2] = up.y / turn;
            gridPlace[3] = up.z / turn;
            return gridPlace;
        }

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
            if (dryFixedKey == version)
                return dryFixed;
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
                int[,] at = stepAt;
                int[] order = stepOrder;
                long sKey = long.MinValue, lKey = long.MinValue;
                int il = Mathf.FloorToInt(level / DryLevelStep);
                if (blur > 0)
                {
                    Simplex(g, at, order, dryFrac);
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
                jobOpen = 0;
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
                    if (IsHullPlate)
                    {
                        bool shut = true;
                        for (int k = 0; k < hn && shut; k++)
                            shut = !float.IsPositiveInfinity(dryReach[f * hn + k]);
                        if (shut)
                            dryState[f] = 2;
                    }
                }
                jobCandidates++;
                ProfileDryFaces++;
                if (dryState[f] == 2)
                {
                    for (int k = 0; k < jobCorners.Count; k++)
                    {
                        DryCorner c = jobCorners[k];
                        c.Result ??= new bool[n];
                        c.Result[f] = true;
                        c.Count++;
                    }
                    continue;
                }
                jobOpen++;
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
            // (every face looked at by now: none open, its dryness for good, this mesh)
            if (!dryNone && jobOpen == 0)
            {
                dryFixed = new float[n];
                for (int i = 0; i < n; i++)
                    if (dryState[i] == 2)
                        dryFixed[i] = 1;
                dryFixedKey = version;
            }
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
            float[] w = dryW;
            Array.Clear(w, 0, 5);
            if (blur > 0)
            {
                float[] f = dryFrac;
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
            {
                LastHull = null;
                LastWlBeam = 0;
            }
            LastForce = LastMomentumForce = LastFrictionForce = LastImpactForce = LastCrossflowForce = LastHydrostaticForce = LastWaveForce = LastHydrostaticTorque = LastTorque = Vector3.zero;
            LastRadiationForce = Vector3.zero;
            LastWettedArea = LastPlanform = LastWettedLength = 0;
            LastStrips = 0;
            LastStripPressure = LastImpactPressure = 0;
            LastScoopForce = Vector3.zero;
            LastLimiter = 1;
            Hull = null;
            PolyVerts.Clear();
            PolyCounts.Clear();
            PolyNormals.Clear();
            PolyTris.Clear();
            RimVerts.Clear();
            RimCounts.Clear();
            HsForces.Clear();
            HsForceSum = HsTorqueSum = Vector3.zero;
            HsTorques.Clear();
            HsPoints.Clear();
            HsPressures.Clear();
        }

        /// <summary>Clears the last step's results, and says whether the part can be wet this step.</summary>
        internal bool Prepare()
        {
            Clear(true);
            Vessel vessel = part.vessel;
            if (part.rb == null || vessel == null || part.submergedPortion <= 0)
            {
                LastHull = null;
                LastWlBeam = 0;
                DecayHeldPressure();
                return false;
            }
            if (!State.FloatedOn && vessel.srfSpeed < FloatedOnSpeed)
                State.FloatedOn = true;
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
            // (l2w's MultiplyPoint3x4 and the depth, in plain floats)
            float m00 = l2w.m00, m01 = l2w.m01, m02 = l2w.m02, m03 = l2w.m03, m10 = l2w.m10, m11 = l2w.m11, m12 = l2w.m12, m13 = l2w.m13,
                  m20 = l2w.m20, m21 = l2w.m21, m22 = l2w.m22, m23 = l2w.m23;
            float vux = up.x, vuy = up.y, vuz = up.z, v0x = p0.x, v0y = p0.y, v0z = p0.z;
            for (int i = 0; i < localVerts.Length; i++)
            {
                Vector3 lv = localVerts[i];
                float wx = m00 * lv.x + m01 * lv.y + m02 * lv.z + m03;
                float wy = m10 * lv.x + m11 * lv.y + m12 * lv.z + m13;
                float wz = m20 * lv.x + m21 * lv.y + m22 * lv.z + m23;
                worldVerts[i] = new Vector3(wx, wy, wz);
                float d = (float)(depth0 - ((wx - v0x) * vux + (wy - v0y) * vuy + (wz - v0z) * vuz));
                depths[i] = d;
                any |= d > 0;
                top = Math.Min(top, d);
                bottom = Math.Max(bottom, d);
            }
            long lap = Lap(SecGatherVerts, t0);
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
            lap = Lap(SecGatherShadowDry, lap);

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

            lap = Lap(SecGatherContacts, lap);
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
                    HsForceSum += f;
                    HsTorqueSum += HsTorques[HsTorques.Count - 1];
                    HsPoints.Add(at);
                    HsPressures.Add(float.MaxValue);
                }
            }

            // (the band above the water a planing bottom's piled-up water can reach: PartHydrodynamics.PileUpWetting)
            float rimBand = PartHydrodynamics.PileUpWetting > 0 && !Foil ? (float)((Math.PI / 2 - 1) * Math.Max(0, bottom)) : 0;
            // (in plain floats: Mono calls each Vector3 operator)
            float comx = com.x, comy = com.y, comz = com.z, upx = up.x, upy = up.y, upz = up.z;
            float[] gx = clipX, gy = clipY, gz = clipZ, gd = clipD;
            // (the pieces written into their buffers' arrays in place, the counts set after)
            bool pressure = OwnsBuoyancy && !sealedIn, foil = Foil;
            Vector3[] hsF = HsForces.Items, hsT = HsTorques.Items, hsP = HsPoints.Items, pNormal = PolyNormals.Items;
            float[] hsPr = HsPressures.Items;
            int[] pCount = PolyCounts.Items, pTri = PolyTris.Items;
            int hsN = HsForces.Count, hsRoom = Math.Min(Math.Min(hsF.Length, hsT.Length), Math.Min(hsP.Length, hsPr.Length));
            int polyN = PolyCounts.Count, polyRoom = Math.Min(pCount.Length, Math.Min(pNormal.Length, pTri.Length));
            for (int i = 0; i + 2 < tris.Length; i += 3)
            {
                int a = tris[i], b = tris[i + 1], c = tris[i + 2];
                float da = depths[a], db = depths[b], dc = depths[c];
                if (rimBand > 0 && (da <= 0 || db <= 0 || dc <= 0) && (da > -rimBand || db > -rimBand || dc > -rimBand) &&
                    i / 3 < capStart && !(shadow != null && shadow[i / 3]) && !(anyContact && contactStamp[i / 3] == stamp) &&
                    !(dryF != null && dryF[i / 3] >= 0.5f))
                    AddRim(worldVerts[a], da, worldVerts[b], db, worldVerts[c], dc, up, rimBand);
                if (da <= 0 && db <= 0 && dc <= 0)
                    continue;
                ProfileTrianglesTested++;
                Vector3 va = worldVerts[a], vb = worldVerts[b], vc = worldVerts[c];
                float e1x = vb.x - va.x, e1y = vb.y - va.y, e1z = vb.z - va.z, e2x = vc.x - va.x, e2y = vc.y - va.y, e2z = vc.z - va.z;
                float nx = e1y * e2z - e1z * e2y, ny = e1z * e2x - e1x * e2z, nz = e1x * e2y - e1y * e2x;
                float n2 = nx * nx + ny * ny + nz * nz;
                if (n2 < 1e-12f)
                    continue;
                float nm = Mathf.Sqrt(n2);
                nx /= nm;
                ny /= nm;
                nz /= nm;
                // (the part under the water, Sutherland-Hodgman against depth > 0: each vertex's depth with it, a
                // crossing's the surface's)
                int m = 0;
                ClipEdge(in va, da, in vb, db, gx, gy, gz, gd, ref m);
                ClipEdge(in vb, db, in vc, dc, gx, gy, gz, gd, ref m);
                ClipEdge(in vc, dc, in va, da, gx, gy, gz, gd, ref m);
                if (m < 3)
                    continue;
                // (a part sealed inside others is dry: no pressure)
                // (a sealed face looking into another wet part keeps its pressure: the other's face against it
                // cancels it, and each part's buoyancy stays its own, so no part feels the water's level push; only a
                // face sealed in over air, a void the parts close in, loses it)
                if (pressure)
                {
                    if (hsN + m - 2 > hsRoom)
                    {
                        hsF = HsForces.Room(hsN, m - 2);
                        hsT = HsTorques.Room(hsN, m - 2);
                        hsP = HsPoints.Room(hsN, m - 2);
                        hsPr = HsPressures.Room(hsN, m - 2);
                        hsRoom = Math.Min(Math.Min(hsF.Length, hsT.Length), Math.Min(hsP.Length, hsPr.Length));
                    }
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
                    float pnx = nx, pny = ny, pnz = nz;
                    if (dryness > 0)
                    {
                        float nu = (nx * upx + ny * upy + nz * upz) * dryness;
                        pnx = nx - upx * nu;
                        pny = ny - upy * nu;
                        pnz = nz - upz * nu;
                    }
                    // (each vertex's depth as the clip had it: a corner's its own, a crossing's the surface's)
                    float ox = gx[0], oy = gy[0], oz = gz[0], po = gd[0];
                    float rox = ox - comx, roy = oy - comy, roz = oz - comz;
                    for (int j = 1; j + 1 < m; j++)
                    {
                        float q1x = gx[j], q1y = gy[j], q1z = gz[j], q2x = gx[j + 1], q2y = gy[j + 1], q2z = gz[j + 1];
                        float ax = q1x - ox, ay = q1y - oy, az = q1z - oz, bx = q2x - ox, by = q2y - oy, bz = q2z - oz;
                        float ta = 0.5f * ((ay * bz - az * by) * nx + (az * bx - ax * bz) * ny + (ax * by - ay * bx) * nz);
                        if (ta <= 0)
                            continue;
                        float p1 = gd[j], p2 = gd[j + 1];
                        float ps = po + p1 + p2;
                        if (ps <= 0)
                            continue;
                        float r1x = q1x - comx, r1y = q1y - comy, r1z = q1z - comz, r2x = q2x - comx, r2y = q2y - comy, r2z = q2z - comz;
                        // (the integral of depth * r, times scale)
                        float mk = ta / 12f * scale;
                        float msx = (po * rox + p1 * r1x + p2 * r2x + ps * (rox + r1x + r2x)) * mk;
                        float msy = (po * roy + p1 * r1y + p2 * r2y + ps * (roy + r1y + r2y)) * mk;
                        float msz = (po * roz + p1 * r1z + p2 * r2z + ps * (roz + r1z + r2z)) * mk;
                        float fs = scale * ta * ps / 3f;
                        ref Vector3 hf = ref hsF[hsN];
                        hf.x = -pnx * fs;
                        hf.y = -pny * fs;
                        hf.z = -pnz * fs;
                        // (the moment's cross the force's direction, -pn)
                        ref Vector3 ht = ref hsT[hsN];
                        ht.x = -(msy * pnz - msz * pny);
                        ht.y = -(msz * pnx - msx * pnz);
                        ht.z = -(msx * pny - msy * pnx);
                        HsForceSum.x += hf.x;
                        HsForceSum.y += hf.y;
                        HsForceSum.z += hf.z;
                        HsTorqueSum.x += ht.x;
                        HsTorqueSum.y += ht.y;
                        HsTorqueSum.z += ht.z;
                        ref Vector3 hp = ref hsP[hsN];
                        hp.x = (ox + q1x + q2x) / 3f;
                        hp.y = (oy + q1y + q2y) / 3f;
                        hp.z = (oz + q1z + q2z) / 3f;
                        hsPr[hsN++] = scale * ps / 3f;
                    }
                }
                if (foil || i / 3 >= capStart || anyContact && contactStamp[i / 3] == stamp || shadow != null && shadow[i / 3] ||
                    dryF != null && dryF[i / 3] >= 0.5f)
                    continue;
                for (int j = 0; j < m; j++)
                    PolyVerts.Add(new Vector3(gx[j], gy[j], gz[j]));
                if (polyN == polyRoom)
                {
                    pCount = PolyCounts.Room(polyN, 1);
                    pNormal = PolyNormals.Room(polyN, 1);
                    pTri = PolyTris.Room(polyN, 1);
                    polyRoom = Math.Min(pCount.Length, Math.Min(pNormal.Length, pTri.Length));
                }
                pCount[polyN] = m;
                ref Vector3 pn = ref pNormal[polyN];
                pn.x = nx;
                pn.y = ny;
                pn.z = nz;
                pTri[polyN++] = i / 3;
            }
            HsForces.Count = HsTorques.Count = HsPoints.Count = HsPressures.Count = hsN;
            PolyCounts.Count = PolyNormals.Count = PolyTris.Count = polyN;
            ProfilePolygons += polyN;
            Lap(SecGatherClip, lap);
            ProfileGatherTicks += Stopwatch.GetTimestamp() - t0;
            return polyN > 0 || hsN > 0;
        }

        // a triangle's piece in the band above the water (heights 0 to band), if it faces down past FaceThreshold
        private void AddRim(Vector3 va, float da, Vector3 vb, float db, Vector3 vc, float dc, Vector3 up, float band)
        {
            Vector3 n = Vector3.Cross(vb - va, vc - va);
            float nm = n.magnitude;
            if (nm < 1e-9f || -Vector3.Dot(n, up) / nm <= PartHydrodynamics.FaceThreshold)
                return;
            // (above the water: height -depth > 0; then under the band's top: band - height > 0)
            int m = 0;
            ClipEdge(va, -da, vb, -db, rimX, rimY, rimZ, rimD, ref m);
            ClipEdge(vb, -db, vc, -dc, rimX, rimY, rimZ, rimD, ref m);
            ClipEdge(vc, -dc, va, -da, rimX, rimY, rimZ, rimD, ref m);
            if (m < 3)
                return;
            int m2 = 0;
            for (int j = 0; j < m; j++)
            {
                int j1 = j + 1 < m ? j + 1 : 0;
                ClipEdge(new Vector3(rimX[j], rimY[j], rimZ[j]), band - rimD[j], new Vector3(rimX[j1], rimY[j1], rimZ[j1]), band - rimD[j1],
                         rimX2, rimY2, rimZ2, rimD2, ref m2);
            }
            if (m2 < 3)
                return;
            for (int j = 0; j < m2; j++)
                RimVerts.Add(new Vector3(rimX2[j], rimY2[j], rimZ2[j]));
            RimCounts.Add(m2);
        }

        // Sutherland-Hodgman against depth > 0, an edge: emits its start vertex if under, and the crossing (at depth 0)
        private static void ClipEdge(in Vector3 p, float dp, in Vector3 q, float dq, float[] x, float[] y, float[] z, float[] d, ref int m)
        {
            if (dp > 0)
            {
                x[m] = p.x;
                y[m] = p.y;
                z[m] = p.z;
                d[m++] = dp;
            }
            if (dp > 0 != dq > 0)
            {
                float t = dp / (dp - dq);
                x[m] = p.x + (q.x - p.x) * t;
                y[m] = p.y + (q.y - p.y) * t;
                z[m] = p.z + (q.z - p.z) * t;
                d[m++] = 0;
            }
        }
    }

    /// <summary>
    /// A step's values, added in order: a List's Add, Count and indexer over an array that Clear keeps as it is
    /// (List.Clear zeroes all it held: each step, every wet piece's vertices and forces). Items, up to Count, for the
    /// loops over them.
    /// </summary>
    internal sealed class StepBuffer<T> where T : struct
    {
        public T[] Items = new T[16];
        public int Count;

        public T this[int i] => Items[i];

        public void Clear() => Count = 0;

        public void Add(T value)
        {
            if (Count == Items.Length)
                Array.Resize(ref Items, 2 * Count);
            Items[Count++] = value;
        }

        /// <summary>Items with room for more past its first count (those kept), to write them in place; Count is
        /// the caller's to set.</summary>
        public T[] Room(int count, int more)
        {
            if (count + more > Items.Length)
            {
                var grown = new T[Math.Max(count + more, 2 * Items.Length)];
                Array.Copy(Items, grown, count);
                Items = grown;
            }
            return Items;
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
        // the waterline's beam, displacement model or not (m; 0: no waterline): the strips' length (StripBeams)
        public double WlBeam;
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
        private Piece[] pieces = new Piece[256];
        private int pieceCount;
        // (this step's: the bottom just above the water in strips, PartHydrodynamics.RimVerts: its area, planform, its
        // heights above the water)
        private struct RimPiece
        {
            public int Strip;
            public float Area, Plan, HLo, HHi;
        }
        private RimPiece[] rims = new RimPiece[64];
        private int rimCount;
        // (this step's: the parts' wet polygons' vertices in the hull's frame, x along the flow, y across it, z up, from
        // its first part's origin; each part's first of them; each part's CoM)
        private float[] frameX = new float[256], frameY = new float[256], frameZ = new float[256];
        // (the pieces' polygon being cut into strips: the rest of it, the piece cut off, and what lies beyond the cut)
        private readonly FramePoly polyRest = new FramePoly(), polyCut = new FramePoly(), polyBeyond = new FramePoly();

        private sealed class FramePoly
        {
            public float[] X = new float[16], Y = new float[16], Z = new float[16];
            public int N;

            public void Ensure(int size)
            {
                if (X.Length >= size)
                    return;
                size = Math.Max(size, 2 * X.Length);
                Array.Resize(ref X, size);
                Array.Resize(ref Y, size);
                Array.Resize(ref Z, size);
            }
        }
        private int[] frameStart = new int[8];
        private Vector3[] comOf = new Vector3[8];
        // (per part, this step: the forces and moments gathered on it, N and N m)
        private Vector3[] impactOf = new Vector3[8], torqueOf = new Vector3[8], impactTorqueOf = new Vector3[8], radiationOf = new Vector3[8],
                          radTorqueOf = new Vector3[8], momentumOf = new Vector3[8], crossflowOf = new Vector3[8], frictionOf = new Vector3[8];
        private double[] wettedOf = new double[8];
        // (its strips' planform-weighted centroids and planform, for its open bottom's drag)
        private Vector3[] wetAtOf = new Vector3[8];
        private double[] wetPlanOf = new double[8];
        // (the same of its strips loaded past its bottom's strength: where it tears)
        private Vector3[] overAtOf = new Vector3[8];
        private double[] overPlanOf = new double[8];
        // (radiation damping's per strip: its force per planform and vertical speed, its strip's mean vertical speed)
        private readonly double[] radC = new double[PartHydrodynamics.MaxStrips], radMean = new double[PartHydrodynamics.MaxStrips];
        // (each strip's threshold for a face to be its bottom's, top's or a side's, and the band it comes in over)
        private readonly float[] faceT = new float[PartHydrodynamics.MaxStrips], faceBand = new float[PartHydrodynamics.MaxStrips];
        // (the hull's parts, by index)
        private PartHydrodynamics[] hullParts = new PartHydrodynamics[8];
        // (how far the flow clears a transom at each strip, 0 to 1: TransomClearFn)
        private readonly double[] cleared = new double[PartHydrodynamics.MaxStrips];

        private static void Zeroed<T>(ref T[] a, int n)
        {
            if (a.Length < n)
                a = new T[Math.Max(n, 2 * a.Length)];
            else
                Array.Clear(a, 0, n);
        }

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
            public float[] SpanLo, SpanHi; // lateral extents of its downward-facing pieces (SpanCount), merged into wetted widths
            public int SpanCount;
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
            public double Steady;        // the share of Load from the hull's speed alone (its V from U along the flow) (N)
            public double SteadyCross;   // the crossflow share of Steady (N)
            public Vector3 Normal, Point;
            public double V, Width;
            public double Ma;            // its added mass per length (kg/m)
            public double SubLoad;       // under the water: its own U d(m_a V) (the afterbody's recovered share) and crossflow (N)
            public double SubCrossflow;  // the crossflow share of SubLoad (N)
            public bool Separated;       // its m_a V well below the run's peak: the flow has left the bottom
            public int RunEnd;           // in a run: the run's last (aftmost) strip; -1 none
            public double LatSum, DownSum; // its bottom pieces' planform-weighted |n across| and n down: tan(deadrise)
            public double Spray;         // the whisker spray's drag on it (N, against the flow)
            public double RimArea, RimPlan; // the bottom its piled-up water wets above the calm water's: area, planform (m2)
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
            PartHydrodynamics.Lap(PartHydrodynamics.SecPrepare, t0);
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
                long lap = Stopwatch.GetTimestamp();
                Group(vessel);
                PartHydrodynamics.Lap(PartHydrodynamics.SecGroup, lap);
                PartHydrodynamics.ProfileHulls += hulls.Count;
                foreach (HullResult h in hulls)
                {
                    SolveHull(h, vessel);
                    lap = Stopwatch.GetTimestamp();
                    ApplyHullDamping(h);
                    PartHydrodynamics.Lap(PartHydrodynamics.SecHullDamping, lap);
                }
                lap = Stopwatch.GetTimestamp();
                VesselLoads(vessel);
                PartHydrodynamics.Lap(PartHydrodynamics.SecVesselLoads, lap);
                solvedThisStep = true;
            }
            PartHydrodynamics.ProfileSolveTicks += Stopwatch.GetTimestamp() - t0 - gathered;
        }

        // hulls: wet parts whose wet surfaces share a lane of water (overlap across the flow) and touch along it
        private void Group(Vessel vessel)
        {
            int n = wet.Count;
            if (n == 1)
            {
                // (one wet part: its own hull, no ranges to compare)
                if (hulls.Count == 0)
                    hulls.Add(new HullResult());
                hulls[0].Parts.Clear();
                hulls[0].Parts.Add(wet[0]);
                hulls.RemoveRange(1, hulls.Count - 1);
                return;
            }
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
            // (in plain floats: Mono calls each Vector3 operator)
            float xHx = xHat.x, xHy = xHat.y, xHz = xHat.z, yHx = yHat.x, yHy = yHat.y, yHz = yHat.z;
            float ox = o.x, oy = o.y, oz = o.z;
            for (int i = 0; i < n; i++)
            {
                groupOf[i] = i;
                float x0 = float.MaxValue, x1 = float.MinValue, y0 = float.MaxValue, y1 = float.MinValue;
                Vector3[] pv = wet[i].PolyVerts.Items;
                int count = wet[i].PolyVerts.Count;
                for (int j = 0; j < count; j++)
                {
                    Vector3 p = pv[j];
                    float rx = p.x - ox, ry = p.y - oy, rz = p.z - oz;
                    float x = rx * xHx + ry * xHy + rz * xHz, y = rx * yHx + ry * yHy + rz * yHz;
                    if (x < x0)
                        x0 = x;
                    if (x > x1)
                        x1 = x;
                    if (y < y0)
                        y0 = y;
                    if (y > y1)
                        y1 = y;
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
            long lap = Stopwatch.GetTimestamp();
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
            // the flow: the hull's own (its parts' mass-weighted velocity). Its parts move with the hull as one rigid body
            // (its centre of mass's velocity and its spin): a hull of many parts flexes at its joints, and a part's own
            // shaking taken as its speed into the water fed the impact and momentum terms (a 635-part ship built of
            // armour panels: 81 MN of impact in one step at a 1 m/s descent, each bottom panel hung from its neighbour by
            // one joint carrying the ship's weight). Its spin from its angular momentum about its centre of mass over its
            // inertia (RigidMotion): the joints' forces between its parts keep that, where its parts' own spins, averaged,
            // took their shaking in (panels flailing at 7-24 rad/s read as 1.6 rad/s on a 650 t ship at rest, 60 m/s at
            // its ends into the water)
            RigidMotion(parts, out Vector3 vCom, out Vector3 cHull, out Vector3 wHull, out _);
            vCom += frame;
            Vector3 vh = vCom - up * Vector3.Dot(vCom, up);
            float U = vh.magnitude;
            Transform tf = first.part.partTransform;
            Vector3 xHat = U > 0.05f ? vh / U : Vector3.ProjectOnPlane(tf.up, up).normalized;
            if (xHat.sqrMagnitude < 0.5f)
                xHat = Vector3.ProjectOnPlane(tf.forward, up).normalized;

            // the wet polygons' vertices in the hull's frame, once (the strips' clipping, depths, spans and sections all
            // work in it; in plain floats, as the pieces below: Mono calls each Vector3 operator)
            Vector3 yHat = Vector3.Cross(up, xHat);
            float xHx = xHat.x, xHy = xHat.y, xHz = xHat.z, yHx = yHat.x, yHy = yHat.y, yHz = yHat.z, uHx = up.x, uHy = up.y, uHz = up.z;
            float p0x = p0.x, p0y = p0.y, p0z = p0.z;
            float xMin = float.MaxValue, xMax = float.MinValue;
            if (frameStart.Length < parts.Count + 1)
                frameStart = new int[Math.Max(parts.Count + 1, 2 * frameStart.Length)];
            int nFrame = 0;
            for (int pi = 0; pi < parts.Count; pi++)
                nFrame += parts[pi].PolyVerts.Count;
            if (frameX.Length < nFrame)
            {
                int size = Math.Max(nFrame, 2 * frameX.Length);
                frameX = new float[size];
                frameY = new float[size];
                frameZ = new float[size];
            }
            nFrame = 0;
            for (int pi = 0; pi < parts.Count; pi++)
            {
                frameStart[pi] = nFrame;
                Vector3[] pv = parts[pi].PolyVerts.Items;
                int count = parts[pi].PolyVerts.Count;
                for (int j = 0; j < count; j++)
                {
                    Vector3 w = pv[j];
                    float rx = w.x - p0x, ry = w.y - p0y, rz = w.z - p0z;
                    float x = rx * xHx + ry * xHy + rz * xHz;
                    frameX[nFrame] = x;
                    frameY[nFrame] = rx * yHx + ry * yHy + rz * yHz;
                    frameZ[nFrame++] = rx * uHx + ry * uHy + rz * uHz;
                    if (x < xMin)
                        xMin = x;
                    if (x > xMax)
                        xMax = x;
                }
            }
            frameStart[parts.Count] = nFrame;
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
                PartHydrodynamics.Lap(PartHydrodynamics.SecHullSetup, lap);
                return;
            }

            foreach (PartHydrodynamics hd in parts)
                if (!hd.Foil)
                    hd.LastHull = hull;
            double wettedLength = xMax - xMin;
            double lastBeam = 0;
            foreach (PartHydrodynamics hd in parts)
                lastBeam = Math.Max(lastBeam, hd.LastWlBeam);
            double stripLength = lastBeam > 0 ? Math.Min(PartHydrodynamics.StripLength, PartHydrodynamics.StripBeams * lastBeam) : PartHydrodynamics.StripLength;
            int nStrips = Mathf.Clamp(Mathf.CeilToInt((float)(wettedLength / Math.Max(1e-3, stripLength))),
                                      PartHydrodynamics.MinStrips, PartHydrodynamics.MaxStrips);
            float dx = (float)(wettedLength / nStrips);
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
            pieceCount = 0;
            float wlXMin = float.MaxValue, wlXMax = float.MinValue, waterAbove = first.OriginDepth;
            double transom = 0;
            // (the wet surface's area moments in the level plane, from p0: its axis; the bottom's per strip: radiation
            // damping's extent, planform and planform-weighted vertical speed)
            double aw = 0, ax = 0, ay = 0, axx = 0, axy = 0, ayy = 0;
            for (int k = 0; k < nStrips; k++)
            {
                radLo[k] = float.MaxValue;
                radHi[k] = float.MinValue;
                radArea[k] = radW[k] = 0;
            }

            double re = Math.Max(1e5, U * wettedLength / KinematicViscosity);
            double lg = Math.Log10(re) - 2;
            double cf = 0.075 / (lg * lg);
            float frictionK = (float)(0.5 * rho * cf);
            float transomX = (float)(0.05 * wettedLength);

            // under the water the top faces are a bottom too (each section's 1 - sec: how far under); at the surface a top
            // face pushed into the water takes impact pressure instead
            int nParts = parts.Count;
            Zeroed(ref impactOf, nParts);
            Zeroed(ref torqueOf, nParts);   // of LastForce, about each part's CoM (N m)
            Zeroed(ref impactTorqueOf, nParts);
            Zeroed(ref radiationOf, nParts);
            Zeroed(ref radTorqueOf, nParts);
            Zeroed(ref comOf, nParts);
            PartHydrodynamics.Lap(PartHydrodynamics.SecHullSetup, lap);
            long piecesT0 = Stopwatch.GetTimestamp();
            FramePoly rest = polyRest, cut = polyCut, beyond = polyBeyond;
            for (int pi = 0; pi < nParts; pi++)
            {
                PartHydrodynamics hd = parts[pi];
                Rigidbody rb = hd.part.rb;
                // (its point velocities from the hull's rigid motion at its centre of mass (see vCom): GetPointVelocity's
                // way, without a call into the engine per piece; one part's own state when it is the hull)
                Vector3 rbCom = rb.worldCenterOfMass;
                Vector3 rbVel = vCom + Vector3.Cross(wHull, rbCom - cHull), rbOmega = wHull;
                comOf[pi] = rbCom;
                float vlx = rbVel.x, vly = rbVel.y, vlz = rbVel.z, omx = rbOmega.x, omy = rbOmega.y, omz = rbOmega.z;
                float cmx = rbCom.x, cmy = rbCom.y, cmz = rbCom.z;
                // (a frame point's depth below this part's own water level: depthAt - z)
                float depthAt = hd.OriginDepth - Vector3.Dot(p0 - hd.Origin, up);
                int at = frameStart[pi];
                int[] polyCounts = hd.PolyCounts.Items, polyTris = hd.PolyTris.Items;
                Vector3[] polyNormals = hd.PolyNormals.Items;
                int nPoly = hd.PolyCounts.Count;
                for (int poly = 0; poly < nPoly; poly++)
                {
                    int count = polyCounts[poly];
                    Vector3 n = polyNormals[poly];
                    float nwx = n.x, nwy = n.y, nwz = n.z;
                    float nfx = nwx * xHx + nwy * xHy + nwz * xHz, nfy = nwx * yHx + nwy * yHy + nwz * yHz, nfz = nwx * uHx + nwy * uHy + nwz * uHz;
                    float down = -nfz, lat = nfy, axial = Math.Abs(nfx);
                    // the strips this polygon spans
                    float pxMin = float.MaxValue, pxMax = float.MinValue;
                    for (int j = 0; j < count; j++)
                    {
                        float x = frameX[at + j];
                        if (x < pxMin)
                            pxMin = x;
                        if (x > pxMax)
                            pxMax = x;
                    }
                    int last = nStrips - 1, k0 = (int)((pxMin - xMin) / dx), k1 = (int)((pxMax - xMin) / dx);
                    k0 = k0 < 0 ? 0 : k0 > last ? last : k0;
                    k1 = k1 < 0 ? 0 : k1 > last ? last : k1;
                    // (cut at each strip's far side in turn: the piece in it, the rest on to the next; the last as it is.
                    // All in one strip: the polygon where it lies in the frame, no copy of it)
                    if (k1 > k0)
                    {
                        int room = 2 * count + 2 * (k1 - k0) + 4;
                        rest.Ensure(room);
                        cut.Ensure(room);
                        beyond.Ensure(room);
                        float[] toX = rest.X, toY = rest.Y, toZ = rest.Z;
                        for (int j = 0; j < count; j++)
                        {
                            toX[j] = frameX[at + j];
                            toY[j] = frameY[at + j];
                            toZ[j] = frameZ[at + j];
                        }
                        rest.N = count;
                    }
                    for (int k = k0; k <= k1; k++)
                    {
                        // (the piece: its vertices from q0 to qEnd in qx, qy, qz)
                        float[] qx = frameX, qy = frameY, qz = frameZ;
                        int q0 = at, pn = count;
                        if (k1 > k0)
                        {
                            FramePoly piece = rest;
                            if (k < k1)
                            {
                                SplitAt(rest, cut, beyond, xMin + (k + 1) * dx);
                                piece = cut;
                            }
                            qx = piece.X;
                            qy = piece.Y;
                            qz = piece.Z;
                            q0 = 0;
                            pn = piece.N;
                        }
                        int qEnd = q0 + pn;
                        float area = 0, cfx = 0, cfy = 0, cfz = 0;
                        if (pn >= 3)
                        {
                            // its area and centroid (fan from its first vertex, each triangle's signed by the normal)
                            float ox = qx[q0], oy = qy[q0], oz = qz[q0];
                            for (int j = q0 + 1; j + 1 < qEnd; j++)
                            {
                                float e1x = qx[j] - ox, e1y = qy[j] - oy, e1z = qz[j] - oz, e2x = qx[j + 1] - ox, e2y = qy[j + 1] - oy, e2z = qz[j + 1] - oz;
                                float ta = 0.5f * ((e1y * e2z - e1z * e2y) * nfx + (e1z * e2x - e1x * e2z) * nfy + (e1x * e2y - e1y * e2x) * nfz);
                                area += ta;
                                float t3 = ta / 3;
                                cfx += (ox + qx[j] + qx[j + 1]) * t3;
                                cfy += (oy + qy[j] + qy[j + 1]) * t3;
                                cfz += (oz + qz[j] + qz[j + 1]) * t3;
                            }
                            if (area > 1e-9f)
                            {
                                cfx /= area;
                                cfy /= area;
                                cfz /= area;
                            }
                            else
                                area = 0;
                        }
                        if (area > 0)
                        {
                            // its section's depths and waterline, its spans across (the bottom's and top's) and up and
                            // down (a side's)
                            float yLo = float.MaxValue, yHi = float.MinValue, uLo = float.MaxValue, uHi = float.MinValue;
                            float sTop = secTop[k], sBottom = secBottom[k];
                            for (int j = q0; j < qEnd; j++)
                            {
                                float y = qy[j], z = qz[j];
                                float d = depthAt - z;   // (its own water level's)
                                if (d < sTop)
                                    sTop = d;
                                if (d > sBottom)
                                    sBottom = d;
                                if (d < WaterlineBand)
                                {
                                    if (y < wlLo[k])
                                        wlLo[k] = y;
                                    if (y > wlHi[k])
                                        wlHi[k] = y;
                                    float x = qx[j];
                                    if (x < wlXMin)
                                        wlXMin = x;
                                    if (x > wlXMax)
                                        wlXMax = x;
                                }
                                if (y < yLo)
                                    yLo = y;
                                if (y > yHi)
                                    yHi = y;
                                if (z < uLo)
                                    uLo = z;
                                if (z > uHi)
                                    uHi = z;
                            }
                            secTop[k] = sTop;
                            secBottom[k] = sBottom;

                            // its centroid in the world, its point velocity (the part's), its normal speed and slip
                            float cwx = p0x + xHx * cfx + yHx * cfy + uHx * cfz;
                            float cwy = p0y + xHy * cfx + yHy * cfy + uHy * cfz;
                            float cwz = p0z + xHz * cfx + yHz * cfy + uHz * cfz;
                            float rx = cwx - cmx, ry = cwy - cmy, rz = cwz - cmz;
                            float vx = vlx + (omy * rz - omz * ry), vy = vly + (omz * rx - omx * rz), vz = vlz + (omx * ry - omy * rx);
                            float vn = vx * nwx + vy * nwy + vz * nwz;
                            // skin friction against the surface's own slip through the water
                            float vtx = vx - nwx * vn, vty = vy - nwy * vn, vtz = vz - nwz * vn;
                            float vtm = (float)Math.Sqrt(vtx * vtx + vty * vty + vtz * vtz);
                            ref Share sh = ref ShareOf(ref strips[k], pi);
                            sh.WettedArea += area;
                            sh.FrictionWeight += area;
                            sh.FrictionPoint.x += cwx * area;
                            sh.FrictionPoint.y += cwy * area;
                            sh.FrictionPoint.z += cwz * area;
                            if (vtm > 1e-3f)
                            {
                                float fk = frictionK * vtm * area;
                                sh.Friction.x -= vtx * fk;
                                sh.Friction.y -= vty * fk;
                                sh.Friction.z -= vtz * fk;
                            }

                            // the piece, for its strips once its section's depth is known
                            if (pieceCount == pieces.Length)
                                Array.Resize(ref pieces, 2 * pieces.Length);
                            ref Piece pc = ref pieces[pieceCount++];
                            pc.Part = pi;
                            pc.Strip = k;
                            pc.Tri = polyTris[poly];
                            pc.Area = area;
                            pc.Down = down;
                            pc.Lat = lat;
                            pc.Vn = vn;
                            pc.Axial = axial;
                            pc.N = n;
                            pc.Centroid = new Vector3(cwx, cwy, cwz);
                            pc.V = new Vector3(vx, vy, vz);
                            pc.SpanAcross = new Vector2(yLo, yHi);
                            pc.SpanUp = new Vector2(uLo, uHi);
                            // its section's area (r.n across the flow)
                            float rn = cfy * nfy + cfz * nfz;
                            secArea[k] += area * rn;
                            // (from a point on the water's surface: the section closed by the waterplane)
                            secWl[k] += area * (rn - waterAbove * nfz);
                            // (an immersed transom: the aft-facing faces at the stern)
                            float aft = -nfx;
                            if (aft > 0.7f && cfx - xMin < transomX)
                                transom += area * aft;
                            // (the hull's axis: the wet surface's moments)
                            aw += area;
                            ax += area * (double)cfx;
                            ay += area * (double)cfy;
                            axx += area * (double)cfx * cfx;
                            axy += area * (double)cfx * cfy;
                            ayy += area * (double)cfy * cfy;
                            // (radiation damping: the bottom's)
                            if (down > 0)
                            {
                                double a = area * down;
                                if (yLo < radLo[k])
                                    radLo[k] = yLo;
                                if (yHi > radHi[k])
                                    radHi[k] = yHi;
                                radArea[k] += a;
                                radW[k] += a * (vx * uHx + vy * uHy + vz * uHz);
                            }
                        }
                        if (k < k1)
                        {
                            FramePoly t = rest;
                            rest = beyond;
                            beyond = t;
                        }
                    }
                    at += count;
                }
            }

            // the bottom just above the water, in strips, and as much of it as each strip's piled-up water reaches
            // (PartHydrodynamics.PileUpWetting): up to (pi/2 - 1) times its depth above the water, as a share of each
            // piece's heights
            rimCount = 0;
            if (PartHydrodynamics.PileUpWetting > 0)
            {
                for (int pi = 0; pi < nParts; pi++)
                {
                    PartHydrodynamics hd = parts[pi];
                    if (hd.RimVerts.Count == 0)
                        continue;
                    Vector3[] rv = hd.RimVerts.Items;
                    int[] rimCounts = hd.RimCounts.Items;
                    float depthAt = hd.OriginDepth - Vector3.Dot(p0 - hd.Origin, up);
                    int at = 0;
                    for (int rim = 0, nRim = hd.RimCounts.Count; rim < nRim; rim++)
                    {
                        int count = rimCounts[rim];
                        rest.Ensure(2 * count + 2 * nStrips + 4);
                        cut.Ensure(2 * count + 2 * nStrips + 4);
                        beyond.Ensure(2 * count + 2 * nStrips + 4);
                        float pxMin = float.MaxValue, pxMax = float.MinValue;
                        for (int j = 0; j < count; j++)
                        {
                            Vector3 w = rv[at + j];
                            float rx = w.x - p0x, ry = w.y - p0y, rz = w.z - p0z;
                            float x = rx * xHx + ry * xHy + rz * xHz;
                            rest.X[j] = x;
                            rest.Y[j] = rx * yHx + ry * yHy + rz * yHz;
                            rest.Z[j] = rx * uHx + ry * uHy + rz * uHz;
                            pxMin = Math.Min(pxMin, x);
                            pxMax = Math.Max(pxMax, x);
                        }
                        rest.N = count;
                        at += count;
                        if (pxMax <= xMin || pxMin >= xMin + nStrips * dx)
                            continue;
                        int k0 = Mathf.Clamp((int)((pxMin - xMin) / dx), 0, nStrips - 1);
                        int k1 = Mathf.Clamp((int)((pxMax - xMin) / dx), 0, nStrips - 1);
                        for (int k = k0; k <= k1; k++)
                        {
                            FramePoly piece = rest;
                            if (k < k1)
                            {
                                SplitAt(rest, cut, beyond, xMin + (k + 1) * dx);
                                piece = cut;
                            }
                            int pn = piece.N;
                            if (pn >= 3)
                            {
                                // (its area and planform: the fan's cross products, whole and up)
                                float sx = 0, sy = 0, sz = 0, hLo = float.MaxValue, hHi = float.MinValue;
                                float ox = piece.X[0], oy = piece.Y[0], oz = piece.Z[0];
                                for (int j = 0; j < pn; j++)
                                {
                                    float h = piece.Z[j] - depthAt;
                                    hLo = Math.Min(hLo, h);
                                    hHi = Math.Max(hHi, h);
                                    if (j >= 1 && j + 1 < pn)
                                    {
                                        float e1x = piece.X[j] - ox, e1y = piece.Y[j] - oy, e1z = piece.Z[j] - oz;
                                        float e2x = piece.X[j + 1] - ox, e2y = piece.Y[j + 1] - oy, e2z = piece.Z[j + 1] - oz;
                                        sx += e1y * e2z - e1z * e2y;
                                        sy += e1z * e2x - e1x * e2z;
                                        sz += e1x * e2y - e1y * e2x;
                                    }
                                }
                                float area = 0.5f * Mathf.Sqrt(sx * sx + sy * sy + sz * sz);
                                if (area > 1e-9f)
                                {
                                    if (rimCount == rims.Length)
                                        Array.Resize(ref rims, 2 * rims.Length);
                                    ref RimPiece r = ref rims[rimCount++];
                                    r.Strip = k;
                                    r.Area = area;
                                    r.Plan = 0.5f * Math.Abs(sz);
                                    r.HLo = Math.Max(0, hLo);
                                    r.HHi = Math.Max(r.HLo, hHi);
                                }
                            }
                            if (k < k1)
                            {
                                FramePoly t = rest;
                                rest = beyond;
                                beyond = t;
                            }
                        }
                    }
                }
                for (int i = 0; i < rimCount; i++)
                {
                    ref RimPiece r = ref rims[i];
                    double hk = (Math.PI / 2 - 1) * Math.Max(0, secBottom[r.Strip]);
                    if (hk <= r.HLo)
                        continue;
                    double f = r.HHi > r.HLo + 1e-5f ? Math.Min(1, (hk - r.HLo) / (r.HHi - r.HLo)) : 1;
                    strips[r.Strip].RimArea += r.Area * f;
                    strips[r.Strip].RimPlan += r.Plan * f;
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
            foreach (PartHydrodynamics hd in parts)
                hd.LastWlBeam = hull.WlBeam;

            ProfilePiece(piecesT0);
            long impactT0 = Stopwatch.GetTimestamp();
            // (the displacement model's run is the hull's along its own axis, not the flow's: a hull crabbing across the
            // flow still strikes it with its leading side. Its axis: its wetted surface's long principal axis, level)
            Vector3 ahead = xHat;
            double aheadU = U;
            if (wPlan < 1 && pieceCount > 0)
            {
                // (the pieces' moments, taken as they were made)
                if (aw > 0)
                {
                    double mx = ax / aw, my = ay / aw;
                    double cxx = axx / aw - mx * mx, cxy = axy / aw - mx * my, cyy = ayy / aw - my * my;
                    double th = 0.5 * Math.Atan2(2 * cxy, cxx - cyy);   // (from the flow, within 90 deg: ahead along it)
                    // (the principal axis nearer the flow: hulls side by side spread wider than long; and a footprint near
                    // round has no axis, so the flow's, by degrees)
                    if (Math.Abs(th) > Math.PI / 4)
                        th -= Math.Sign(th) * Math.PI / 2;
                    // (crabbing past 30 deg, the flow's by degrees to 45: there the two axes are alike, and the long one's
                    // turn to the other must not jump)
                    th *= Math.Max(0, Math.Min(1, (Math.PI / 4 - Math.Abs(th)) / (Math.PI / 12)));
                    double spread = cxx + cyy;
                    double aniso = spread > 0 ? Math.Sqrt((cxx - cyy) * (cxx - cyy) + 4 * cxy * cxy) / spread : 0;
                    th *= Math.Max(0, Math.Min(1, (aniso - 0.2) / 0.3));
                    ahead = (float)Math.Cos(th) * xHat + (float)Math.Sin(th) * yHat;
                    aheadU = U * Math.Cos(th);
                }
            }
            // radiation damping: on each bottom piece at the surface, against its strip's mean vertical speed (heave and
            // pitch) and RadiationRollShare of its own about that (roll), on its planform (the strips' bottoms summed as
            // the pieces were made; each strip's factor here, each piece's force with its impact below)
            bool radiating = PartHydrodynamics.RadiationDamping > 0;
            double radWHull = 0, radRoll = 0, radPitch = 0;
            if (radiating)
            {
                // (the hull's heave: its bottom's mean vertical speed; its shape: wetted length over its widest strip)
                double areaAll = 0, wAll = 0, bMax = 0;
                for (int k = 0; k < nStrips; k++)
                    if (radArea[k] > 0 && radHi[k] > radLo[k])
                    {
                        areaAll += radArea[k];
                        wAll += radW[k];
                        bMax = Math.Max(bMax, radHi[k] - radLo[k]);
                    }
                radWHull = areaAll > 0 ? wAll / areaAll : 0;
                double relief = PartHydrodynamics.LongRelief(wettedLength, bMax);
                double round = PartHydrodynamics.RadiationRoundShare;
                double g = first.Gravity;
                radRoll = round + (PartHydrodynamics.RadiationRollShare - round) * relief;
                radPitch = round + (1 - round) * relief;
                for (int k = 0; k < nStrips; k++)
                {
                    radC[k] = 0;
                    if (sec[k] <= 0 || radArea[k] <= 0 || radHi[k] <= radLo[k])
                        continue;
                    radMean[k] = radW[k] / radArea[k];
                    // (gone as the hull gets going, on the strip's beam Froude number from RadiationFadeCv: there the
                    // strips' momentum, m_a V from the point velocity, damps its heave and pitch already; both at a
                    // planing hull's C_V 3-5 set NACA 57-B5's free trim 2.4 deg below TN 716's)
                    double b = radHi[k] - radLo[k], cvk = U / Math.Sqrt(g * Math.Max(0.05, b));
                    double fade = 1 - Mathf.SmoothStep(0, 1, (float)((cvk - PartHydrodynamics.RadiationFadeCv) / (1.5 * PartHydrodynamics.RadiationFadeCv)));
                    if (fade > 0)
                        radC[k] = PartHydrodynamics.RadiationDamping * rho * Math.Sqrt(g * b) * sec[k] * fade;
                }
            }

            // (the lee rays in each part's own space)
            if (hullParts.Length < nParts)
                hullParts = new PartHydrodynamics[Math.Max(nParts, 2 * hullParts.Length)];
            for (int pi = 0; pi < nParts; pi++)
            {
                hullParts[pi] = parts[pi];
                parts[pi].LeeFrame();
            }
            // (each strip's threshold and band for its pieces' facing, below)
            for (int k = 0; k < nStrips; k++)
            {
                faceT[k] = Math.Max(1e-3f, (float)(PartHydrodynamics.FaceThreshold * sec[k]));
                faceBand[k] = (float)(0.1 * (1 - sec[k]));
            }
            float aheadX = ahead.x, aheadY = ahead.y, aheadZ = ahead.z;
            double impactK = 0.5 * PartHydrodynamics.ImpactPressureCoefficient * rho;

            // the pieces in their strips: a side's (looking across the flow, under the water), the bottom's or the top's,
            // from FaceThreshold on as far as their section is at the surface, ramped in over a band of 0.1 as far as it
            // is under (at the surface a step, as the planing model has it; under the water a face sinking through the
            // fade comes in by degrees, its area and its span, not all at once); a face exactly on edge in none
            for (int i = 0; i < pieceCount; i++)
            {
                ref Piece pc = ref pieces[i];
                int k = pc.Strip;
                float down = pc.Down, absLat = Math.Abs(pc.Lat);
                if (radiating && down > 0 && radC[k] > 0)
                {
                    // (heave in full; pitch, the strips' means about it, and roll, each piece about its strip's, by shape)
                    double wMean = radMean[k], wr = radWHull + radPitch * (wMean - radWHull) + radRoll * (pc.V.x * uHx + pc.V.y * uHy + pc.V.z * uHz - wMean);
                    float frk = -(float)(radC[k] * wr * pc.Area * down);
                    AddAt(ref radiationOf[pc.Part], ref radTorqueOf[pc.Part], uHx * frk, uHy * frk, uHz * frk, in pc.Centroid, in comOf[pc.Part]);
                }
                float t = faceT[k], band = faceBand[k];
                float side, bottom, top;
                if (band < 1e-4f)
                {
                    side = absLat > t ? 1 : 0;
                    bottom = down > t ? 1 : 0;
                    top = -down > t ? 1 : 0;
                }
                else
                {
                    // (each held to 0 - 1)
                    side = (absLat - t) / band;
                    side = side < 0 ? 0 : side > 1 ? 1 : side;
                    bottom = (down - t) / band;
                    bottom = bottom < 0 ? 0 : bottom > 1 ? 1 : bottom;
                    top = (-down - t) / band;
                    top = top < 0 ? 0 : top > 1 ? 1 : top;
                }
                if (side > 0)
                    AddPiece(ref (pc.Lat > 0 ? ref stbds[k] : ref ports[k]), in pc, pc.Area * absLat * side, pc.SpanUp.x, pc.SpanUp.y, side);
                if (bottom > 0)
                {
                    ref Strip sk = ref strips[k];
                    AddPiece(ref sk, in pc, pc.Area * down * bottom, pc.SpanAcross.x, pc.SpanAcross.y, bottom);
                    double pf = pc.Area * down * bottom;
                    sk.LatSum += pf * absLat;
                    sk.DownSum += pf * down;
                }
                else if (top > 0)
                    AddPiece(ref tops[k], in pc, pc.Area * -down * top, pc.SpanAcross.x, pc.SpanAcross.y, top);

                // a face pushed into the water, as much as the bottom's strip does not take it (and the flow reaches it,
                // Lee): at the surface as much as
                // its section is there; under the water only a bluff one (looking along the flow, |n.x| 0.9 to 1: a flat
                // end's stagnation pressure, its wake not giving it back), a slender body's nose and sides none (their
                // strips take the flow, the pressure on them recovered further aft)
                // (a displacement hull at the surface: its own run into the water at U gives no steady impact, its
                // pressure given back along the hull but for what the displacement model's resistance stands for (its
                // form drag and its entrance angle take a blunt bow; a bulb's or a sonar dome's round nose recovers its
                // stagnation pressure); the face's motion past that, a slam or a heave, still strikes)
                float vnImpact = pc.Vn;
                if (wPlan < 1)
                    vnImpact -= (float)(aheadU * Math.Max(0, pc.N.x * aheadX + pc.N.y * aheadY + pc.N.z * aheadZ) * (1 - wPlan) * sec[k]);
                if (vnImpact <= 0)
                    continue;
                float bluff = (pc.Axial - 0.9f) / 0.1f;
                bluff = bluff < 0 ? 0 : bluff > 1 ? 1 : bluff;
                float w = (1 - bottom) * (float)(sec[k] + (1 - sec[k]) * bluff);
                if (w <= 0)
                    continue;
                // (the flow must reach it: a face in the lee of the hull, the body right ahead of it upstream, takes no
                // stagnation pressure: a lip behind the 11-A's sternpost, an end cap facing into a cargo bay)
                PartHydrodynamics hp = hullParts[pc.Part];
                if (hp.LeeCached(pc.Tri, k, in pc.Centroid, in pc.N, in pc.V))
                    continue;
                double pImpact = impactK * vnImpact * vnImpact * w;
                if (pImpact > hp.LastImpactPressure)
                    hp.LastImpactPressure = pImpact;
                float fk = -(float)(pImpact * pc.Area);
                AddAt(ref impactOf[pc.Part], ref impactTorqueOf[pc.Part], pc.N.x * fk, pc.N.y * fk, pc.N.z * fk, in pc.Centroid, in comOf[pc.Part]);
            }
            // (each part's impact once: its force and its moment about its CoM, as the pieces' at their points; and its
            // radiation damping's)
            for (int pi = 0; pi < nParts; pi++)
                if (impactOf[pi] != Vector3.zero)
                {
                    torqueOf[pi] += impactTorqueOf[pi];
                    parts[pi].part.AddForce((Vector3d)impactOf[pi] * 0.001);
                    parts[pi].part.AddTorque((Vector3d)impactTorqueOf[pi] * 0.001);
                }
            for (int pi = 0; pi < nParts; pi++)
                if (radiationOf[pi] != Vector3.zero)
                {
                    torqueOf[pi] += radTorqueOf[pi];
                    parts[pi].part.AddForce((Vector3d)radiationOf[pi] * 0.001);
                    parts[pi].part.AddTorque((Vector3d)radTorqueOf[pi] * 0.001);
                }
            Array.Clear(hullParts, 0, nParts);
            PartHydrodynamics.ProfileImpactTicks += Stopwatch.GetTimestamp() - impactT0;
            lap = PartHydrodynamics.Lap(PartHydrodynamics.SecHullPiecesImpact, piecesT0);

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
            double limiter = Math.Min(1, PartHydrodynamics.LimiterShare * mass / Math.Max(1e-9, stiffness * TimeWarp.fixedDeltaTime));

            Entry(parts, strips, nStrips, sec, U, xHat, dx, wettedLength, mass, limiter, impactOf, torqueOf);

            if (PartHydrodynamics.RecordStrips)
                for (int k = nStrips - 1; k >= 0; k--)
                {
                    Strip s = strips[k];
                    if (s.Planform > 0)
                    {
                        Limited(s, limiter, out double lm, out double lc);
                        hull.StripData.Add(((nStrips - 1 - k + 0.5) * dx, s.Width, ka * s.Width * s.Width / 4, s.V, s.Jump,
                                            lm + lc, s.Separated, s.Point));
                    }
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
            // (how far a step's hollow has ventilated, VentStartCv - VentFullCv: the bottom above a wake's line, in the air
            // behind the step, then carries neither hydrostatic pressure nor friction)
            // (the piled-up water's wetting's share: PartHydrodynamics.PileUpWetting)
            double pileShare = PartHydrodynamics.PileUpWetting * ramp * Math.Max(0, Math.Min(1, wPlan));
            double xv = Math.Max(0, Math.Min(1, (cvWide - PartHydrodynamics.VentStartCv) /
                                                (PartHydrodynamics.VentFullCv - PartHydrodynamics.VentStartCv)));
            double vented = xv * xv * (3 - 2 * xv);
            // (the hollow's friction taken: ventilated, or unvented its dead water (DeadWaterDry), as the planing lift is in
            // (the flow leaves a step clean) and the planing model has it)
            double hollowOpen = vented + (1 - vented) * PartHydrodynamics.DeadWaterDry * ramp * Math.Max(0, Math.Min(1, wPlan));
            // (the unvented hollow's suction, Pa: StepSuction)
            double xs = Math.Max(0, Math.Min(1, (cvWide - PartHydrodynamics.StepSuctionFadeCv) /
                                                Math.Max(0.1, PartHydrodynamics.StepSuctionEndCv - PartHydrodynamics.StepSuctionFadeCv)));
            double stepSuction = PartHydrodynamics.StepSuction * 0.5 * rho * U * U * (1 - xs * xs * (3 - 2 * xs)) * Math.Max(0, Math.Min(1, wPlan));
            // (only while the step's chines are under the water: the widest of the steps' (runs ending ahead of more wet
            // hull), its keel's depth less its chines' height above it (half its width times tan(deadrise)), in its widths)
            if (stepSuction > 0)
            {
                int aftK = nStrips;
                for (int k = 0; k < nStrips; k++)
                    if (strips[k].Planform > 0)
                    {
                        aftK = k;
                        break;
                    }
                // (the widest such run's end: an afterbody planing in a wake ends its runs on narrow strips, its chines
                // nowhere near the water)
                double chineIn = 0, widest = 0;
                for (int e = aftK + 1; e < nStrips; e++)
                    if (strips[e].RunEnd == e && strips[e].Width >= widest)
                    {
                        widest = strips[e].Width;
                        double tanB = strips[e].DownSum > 0 ? strips[e].LatSum / strips[e].DownSum : 0;
                        chineIn = (secBottom[e] - 0.5 * strips[e].Width * tanB) / Math.Max(1e-3, strips[e].Width);
                    }
                double xc = Math.Max(0, Math.Min(1, (chineIn - PartHydrodynamics.StepSuctionChineFrom) /
                                                    Math.Max(1e-3, PartHydrodynamics.StepSuctionChine - PartHydrodynamics.StepSuctionChineFrom)));
                stepSuction *= xc * xc * (3 - 2 * xc);
            }

            int wetStrips = 0;
            double planformTotal = 0;
            Zeroed(ref momentumOf, nParts);
            Zeroed(ref crossflowOf, nParts);
            lap = PartHydrodynamics.Lap(PartHydrodynamics.SecHullMomentum, lap);
            Zeroed(ref frictionOf, nParts);
            Zeroed(ref wettedOf, nParts);
            Zeroed(ref wetAtOf, nParts);
            Zeroed(ref wetPlanOf, nParts);
            Zeroed(ref overAtOf, nParts);
            Zeroed(ref overPlanOf, nParts);
            for (int k = 0; k < nStrips; k++)
            {
                ref Strip s = ref strips[k];
                if (s.Planform > 0)
                    wetStrips++;
                double dup = s.Planform > 0 ? Math.Min(1, s.Width * dx / s.Planform) : 1;
                // (its wetted area in a ventilated hollow, or unvented its dead water (DeadWaterDry): above the wake's line
                // (as deep as the hydrostatics take it, its wetted girth the depth's share), or all of it separated with no
                // wake; TN 470's 11-A at 5 - 7 deg, C_V 3 - 4.5, its afterbody 0.12 m2 under the calm water there, ran 1.3 -
                // 1.45x its resistance with friction on it)
                double wetShare = 1;
                if (hollowOpen > 0 && (s.Separated || s.WakeDepth >= 0))
                {
                    double dry = s.WakeDepth < 0 ? 1 : secBottom[k] <= s.WakeDepth ? 1 : s.WakeDepth / Math.Max(1e-4, secBottom[k]);
                    wetShare = 1 - PartHydrodynamics.HollowDry * hollowOpen * sec[k] * dry;
                }
                planformTotal += s.Planform * dup;
                for (int i = 0; i < s.ShareCount; i++)
                {
                    ref Share sh = ref s.Shares[i];
                    PartHydrodynamics hd = parts[sh.Part];
                    if (s.Planform > 0 && sh.Planform > 0)
                    {
                        float w = (float)(sh.Planform / s.Planform);
                        // (the limiter on the surface's share by its load's share from the hull's motion; under the water
                        // on all of it)
                        Limited(s, limiter, out double lm, out double lc);
                        // (liftShare on the momentum's share only: the crossflow, the water's damping, kept)
                        double planing = lm * liftShare + lc;
                        double load = under > 0 ? (sec[k] * planing + (1 - sec[k]) * s.SubLoad * limiter) : planing;
                        double cross = under > 0 ? (sec[k] * lc + (1 - sec[k]) * s.SubCrossflow * limiter) : lc;
                        if (s.Width > 1e-3 && load / (s.Width * dx) > hd.LastStripPressure)
                            hd.LastStripPressure = load / (s.Width * dx);
                        Vector3 f = AcrossUnder(-s.Normal * (float)load * w, xHat, sec[k]);
                        Vector3 fc = AcrossUnder(-s.Normal * (float)cross * w, xHat, sec[k]);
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
                            f -= up * (float)(suction * s.Planform * sec[k]) * w;
                        momentumOf[sh.Part] += f;
                        crossflowOf[sh.Part] += fc;
                        Vector3 at = sh.CentroidSum / (float)sh.Planform;
                        wetAtOf[sh.Part] += sh.CentroidSum * (float)dup;
                        wetPlanOf[sh.Part] += sh.Planform * dup;   // (not its copies: as friction counts it)
                        double strengthHere = hd.HullGrade ? PartHydrodynamics.HullPlateStrength : PartHydrodynamics.BottomStrength;
                        if (strengthHere > 0 && s.Width > 1e-3 && load / (s.Width * dx) > strengthHere)
                        {
                            overAtOf[sh.Part] += sh.CentroidSum * (float)dup;
                            overPlanOf[sh.Part] += sh.Planform * dup;
                        }
                        torqueOf[sh.Part] += Vector3.Cross(at - comOf[sh.Part], f);
                        hd.part.AddForceAtPosition((Vector3d)f * 0.001, (Vector3d)at);
                        // (friction on the bottom its piled-up water wets above the calm water's: a planing run's strip, as
                        // far as the planing lift is in and the planing model has it, at the surface)
                        if (s.RimArea > 0 && pileShare > 0 && !s.Separated && s.WakeDepth < 0 && s.V > 0)
                        {
                            double rimWet = s.RimArea * dup * pileShare * sec[k] * w;
                            Vector3 fr = -xHat * (float)(frictionK * U * U * rimWet);
                            frictionOf[sh.Part] += fr;
                            wettedOf[sh.Part] += rimWet;
                            torqueOf[sh.Part] += Vector3.Cross(at - comOf[sh.Part], fr);
                            hd.part.AddForceAtPosition((Vector3d)fr * 0.001, (Vector3d)at);
                        }
                        // (the whisker spray's drag, with friction)
                        if (s.Spray > 0)
                        {
                            Vector3 fs = -xHat * (float)(s.Spray * sec[k]) * w;
                            frictionOf[sh.Part] += fs;
                            torqueOf[sh.Part] += Vector3.Cross(at - comOf[sh.Part], fs);
                            hd.part.AddForceAtPosition((Vector3d)fs * 0.001, (Vector3d)at);
                        }
                    }
                    wettedOf[sh.Part] += sh.WettedArea * dup * wetShare;
                    if (sh.FrictionWeight <= 0)
                        continue;
                    Vector3 ff = sh.Friction * (float)(dup * wetShare);
                    frictionOf[sh.Part] += ff;
                    Vector3 fat = sh.FrictionPoint / (float)sh.FrictionWeight;
                    torqueOf[sh.Part] += Vector3.Cross(fat - comOf[sh.Part], ff);
                    hd.part.AddForceAtPosition((Vector3d)ff * 0.001, (Vector3d)fat);
                }
            }

            lap = PartHydrodynamics.Lap(PartHydrodynamics.SecHullLoads, lap);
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
                            torqueOf[sh.Part] += Vector3.Cross(at - comOf[sh.Part], f);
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
            double take = 0;
            if (planformTotal > 0 && wettedLength > 0)
            {
                double beam = planformTotal / wettedLength;
                double cv = U / Math.Sqrt(first.Gravity * Math.Max(0.05, beam));
                double x = Math.Max(0, Math.Min(1, (cv - PartHydrodynamics.PlaningBuoyancyStartCv) /
                                                   Math.Max(0.1, PartHydrodynamics.PlaningBuoyancyFullCv - PartHydrodynamics.PlaningBuoyancyStartCv)));
                // (planing only: a section under the water keeps all of its buoyancy, and no step there ventilates)
                take = (1 - PartHydrodynamics.PlaningBuoyancy) * x * x * (3 - 2 * x);
            }
            else
                vented = 0;
            // (near where each run's flow leaves the bottom, its pressure falling to the air's over this length, m: none
            // when the planing model has no share)
            double transomLen = PartHydrodynamics.TransomPressure > 0 && wPlan > 0 && beamWide > 0
                ? Math.Min(U * Math.Sqrt(beamWide / first.Gravity) / PartHydrodynamics.TransomPressure, PartHydrodynamics.TransomMaxBeams * beamWide) : 0;
            bool transomOn = transomLen > 1e-3;
            // (a run ending at the hull's last wet strip leaves it at a transom, into the air; one ending ahead of more
            // hull, at a step, only as its hollow ventilates: until then the water behind it holds the pressure up)
            int aftWet = nStrips;
            for (int k = 0; k < nStrips; k++)
                if (strips[k].Planform > 0)
                {
                    aftWet = k;
                    break;
                }
            // (and only as the flow clears it: on its transom Froude number U / sqrt(g T), T its section's depth there,
            // from TransomClearFn to twice it; a hull drifting or slow keeps its transom wet, its buoyancy whole)
            // (each strip's, once: the pieces of the runs ending at it all ask)
            if (transomOn)
                for (int e = 0; e < nStrips; e++)
                {
                    double fn = U / Math.Sqrt(first.Gravity * Math.Max(0.005, secBottom[e]));
                    double x = Math.Max(0, Math.Min(1, (fn - PartHydrodynamics.TransomClearFn) / Math.Max(1e-3, PartHydrodynamics.TransomClearFn)));
                    cleared[e] = x * x * (3 - 2 * x);
                }
            for (int pi = 0; pi < parts.Count; pi++)
            {
                PartHydrodynamics hd = parts[pi];
                Vector3 hydrostatic = Vector3.zero;
                PartBuoyancy pb = hd.part.partBuoyancy;
                if (hd.OwnsBuoyancy)
                {
                    // the part's own buoyancy: its pressure, times its cfg buoyancy (stock's buoyancyScalar left out); the
                    // separated strips' pressure gone as the step ventilates, and a run's near where its flow leaves
                    Vector3 hsForce = Vector3.zero, hsTorque = Vector3.zero;
                    // (the point the torques were gathered about)
                    Vector3 hsCom = hd.part.rb.worldCenterOfMass;
                    // (none taken: all of it, as Gather summed it)
                    if (take == 0 && vented == 0 && stepSuction == 0 && !transomOn)
                    {
                        hsForce = hd.HsForceSum;
                        hsTorque = hd.HsTorqueSum;
                    }
                    else
                    {
                        // (in plain floats, as the pieces: Mono calls each Vector3 operator)
                        Vector3[] hsF = hd.HsForces.Items, hsT = hd.HsTorques.Items, hsP = hd.HsPoints.Items;
                        float[] hsPr = hd.HsPressures.Items;
                        Vector3 hdOrigin = hd.Origin;
                        float originDepth = hd.OriginDepth, hox = hdOrigin.x, hoy = hdOrigin.y, hoz = hdOrigin.z;
                        float hcx = hsCom.x, hcy = hsCom.y, hcz = hsCom.z;
                        float sfx = 0, sfy = 0, sfz = 0, stx = 0, sty = 0, stz = 0;
                        for (int i = 0, nHs = hd.HsForces.Count; i < nHs; i++)
                        {
                            float px = hsP[i].x, py = hsP[i].y, pz = hsP[i].z;
                            float along = (px - p0x) * xHx + (py - p0y) * xHy + (pz - p0z) * xHz;
                            int k = (int)((along - xMin) / dx);
                            k = k < 0 ? 0 : k > nStrips - 1 ? nStrips - 1 : k;
                            ref Strip sk = ref strips[k];
                            // in a wake (behind a run), the share of the pressure the hollow above its surface takes, as the step
                            // ventilates: all of it above the surface, the wake's depth's share of it below
                            float wake = 0;
                            if (sk.WakeDepth >= 0)
                            {
                                float depth = originDepth - ((px - hox) * uHx + (py - hoy) * uHy + (pz - hoz) * uHz);
                                wake = depth <= sk.WakeDepth ? 1 : sk.WakeDepth / depth;
                            }
                            else if (sk.Separated)
                                wake = 1;
                            float w = (float)((1 - take * sec[k]) * (1 - vented * sec[k] * wake));
                            // (behind a step, its hollow and the afterbody in its wake: the suction, StepSuction)
                            if (stepSuction > 0 && (sk.WakeDepth >= 0 || sk.Separated) && hsPr[i] > 0)
                                w *= (float)(1 - Math.Min(1, stepSuction * sec[k] / hsPr[i]));
                            float fix = hsF[i].x * w, fiy = hsF[i].y * w, fiz = hsF[i].z * w;
                            float tix = hsT[i].x * w, tiy = hsT[i].y * w, tiz = hsT[i].z * w;
                            if (transomOn && sk.RunEnd >= 0)
                            {
                                double d = along - (xMin + sk.RunEnd * dx);
                                double kept = Math.Tanh(Math.Max(0, d) / transomLen);
                                double open = (sk.RunEnd <= aftWet ? 1 : vented) * cleared[sk.RunEnd];
                                // (its lift only: the closed hull's pressure along the flow balanced as it was, the resistance
                                // that leaves already the strips' and waves' (all of it taken, NSS C1 ran 1.3 - 1.4x its tank's
                                // resistance below 6 m/s, ~50 N of it its transom's lost push, rho g T^2 B / 2))
                                float lost = (float)((1 - kept) * sec[k] * wPlan * open);
                                if (lost > 0)
                                {
                                    float fu = (fix * uHx + fiy * uHy + fiz * uHz) * lost;
                                    float ux = uHx * fu, uy = uHy * fu, uz = uHz * fu;
                                    float rx = px - hcx, ry = py - hcy, rz = pz - hcz;
                                    fix -= ux;
                                    fiy -= uy;
                                    fiz -= uz;
                                    tix -= ry * uz - rz * uy;
                                    tiy -= rz * ux - rx * uz;
                                    tiz -= rx * uy - ry * ux;
                                }
                            }
                            sfx += fix;
                            sfy += fiy;
                            sfz += fiz;
                            stx += tix;
                            sty += tiy;
                            stz += tiz;
                        }
                        hsForce = new Vector3(sfx, sfy, sfz);
                        hsTorque = new Vector3(stx, sty, stz);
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
                    hd.LastHydrostaticTorque = Vector3.Cross(pb.lastForcePosition - comOf[pi], hydrostatic);
                }
                // the bottom failing (BottomStrength): its most loaded strip's pressure (BottomLocal; off, its load over
                // its wetted area), held, past its strength; once open, the water it takes in: its momentum's drag at the
                // hole, its volume filling it, the buoyancy of what has come in lost
                double strength = hd.HullGrade ? PartHydrodynamics.HullPlateStrength : PartHydrodynamics.BottomStrength;
                Vector3 scoop = Vector3.zero;
                if (strength > 0 && wettedOf[pi] > 0)
                {
                    double pNow = PartHydrodynamics.BottomLocal ? hd.LastStripPressure
                        : momentumOf[pi].magnitude / Math.Max(wettedOf[pi], PartHydrodynamics.BottomAreaShare * wettedTotal);
                    hd.HeldPressure += (pNow - hd.HeldPressure) * Math.Min(1, TimeWarp.fixedDeltaTime / Math.Max(1e-3, PartHydrodynamics.BottomHoldSec));
                    if (hd.HeldPressure > strength)
                        hd.State.BottomFailed = true;
                }
                else
                    hd.DecayHeldPressure();
                // (failed: torn where its strips are past its strength, the hole the most of that at once, its place the
                // area's centroid as it grew)
                if (hd.State.BottomFailed && overPlanOf[pi] > 0)
                {
                    double open = PartHydrodynamics.BottomOpenShare * overPlanOf[pi];
                    if (open > hd.State.OpenArea)
                    {
                        Vector3 here = hd.part.partTransform.InverseTransformPoint(overAtOf[pi] / (float)overPlanOf[pi]);
                        hd.HoleAt = hd.HoleSet ? Vector3.Lerp(hd.HoleAt, here, (float)((open - hd.State.OpenArea) / open)) : here;
                        hd.HoleSet = true;
                        hd.State.OpenArea = open;
                    }
                }
                Vector3 ls = hd.part.partTransform.lossyScale;
                double room = PartHydrodynamics.FloodMax * hd.MeshVolume * Math.Abs(ls.x * ls.y * ls.z);
                if (hd.State.BottomFailed)
                {
                    double inArea = Math.Min(hd.State.OpenArea, PartHydrodynamics.BottomOpenShare * wetPlanOf[pi]);
                    if (inArea > 0 && U > 0)
                    {
                        double inflow = inArea * U;   // m3/s
                        scoop = -xHat * (float)(rho * inflow * U * 0.001);
                        Vector3 at = hd.HoleSet ? hd.part.partTransform.TransformPoint(hd.HoleAt)
                                     : wetPlanOf[pi] > 0 ? wetAtOf[pi] / (float)wetPlanOf[pi] : comOf[pi];
                        hd.part.AddForceAtPosition((Vector3d)scoop, (Vector3d)at);
                        torqueOf[pi] += Vector3.Cross(at - comOf[pi], scoop * 1000);
                        hd.State.FloodVolume = Math.Min(room, hd.State.FloodVolume + inflow * TimeWarp.fixedDeltaTime);
                    }
                }
                // an engine's intake (IntakeOpenShare): open from its first touch, as much of it in the water as the part
                // is, as far as it faces the way it goes; at its centre
                if (U > 0 && hd.part.submergedPortion > 0 && hd.Intake(out Vector3 inFacing, out Vector3 inAt, out double inArea0))
                {
                    double inArea = inArea0 * Math.Max(0, Vector3.Dot(xHat, inFacing)) * Math.Min(1, hd.part.submergedPortion);
                    if (inArea > 0)
                    {
                        double inflow = inArea * U;
                        Vector3 intake = -xHat * (float)(rho * inflow * U * 0.001);
                        hd.part.AddForceAtPosition((Vector3d)intake, (Vector3d)inAt);
                        torqueOf[pi] += Vector3.Cross(inAt - comOf[pi], intake * 1000);
                        scoop += intake;
                        hd.State.FloodVolume = Math.Min(room, hd.State.FloodVolume + inflow * TimeWarp.fixedDeltaTime);
                    }
                }
                if (hd.State.FloodVolume > 0 && room > 0)
                {
                    float lost = (float)Math.Min(1, hd.State.FloodVolume / (room / Math.Max(1e-6, PartHydrodynamics.FloodMax)));
                    if (hd.OwnsBuoyancy)
                    {
                        hd.part.AddForce((Vector3d)(-hydrostatic * lost));
                        hd.part.AddTorque((Vector3d)(-hd.LastHydrostaticTorque * lost));
                        hydrostatic *= 1 - lost;
                        hd.LastHydrostaticTorque *= 1 - lost;
                    }
                    else if (pb != null)
                    {
                        // (stock's buoyancy, what the planing left of it: hydrostatic is the share taken, pointing down)
                        Vector3 left = pb.lastBuoyantForce + hydrostatic;
                        hd.part.AddForceAtPosition((Vector3d)(-left * lost), (Vector3d)pb.lastForcePosition);
                        hydrostatic -= left * lost;
                        hd.LastHydrostaticTorque = Vector3.Cross(pb.lastForcePosition - comOf[pi], hydrostatic);
                    }
                }
                hd.LastScoopForce = scoop;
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
                hd.LastForce = (momentumOf[pi] + frictionOf[pi] + impactOf[pi] + radiationOf[pi]) * 0.001f + wave + scoop;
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
            PartHydrodynamics.Lap(PartHydrodynamics.SecHullRest, lap);
        }

        // the water's loads on the vessel, once a step after its hulls are solved:
        // - the pressure spread (PartHydrodynamics.RigidLoads): the sum of the hydrostatic forces its wet parts were
        //   given and its moment about the vessel's centre of mass put on every part by its mass, as a rigid body takes
        //   them (m (a + alpha x r), and its own inertia's I alpha), less what each was given itself. The vessel floats
        //   and turns as before; its joints no longer carry the water's standing pressure from the plates it acts on to
        //   the rest, which KSP's joints give under: a 629-part ship's deck plates, pressed down at 0.7 MN a metre under,
        //   sank from their joints to 19 m, their faces still dry as where they were built (VesselMeshes), dragging its
        //   midships down; others were pushed up and away. The flow's forces (impact, momentum, friction) stay on the
        //   parts they act on: brief, and the joints' give under them is the crash's (all of them spread, a ditching
        //   airliner's nose took the impact's turn rigidly, 18 g in a step, and lost both engines)
        // - the joints' damping (PartHydrodynamics.JointDamping): each part's motion off the vessel's rigid motion (its
        //   centre of mass's velocity, and its spin: its angular momentum about that over its inertia) taken down that
        //   share a step. Stock's linear drag on every wet part's rigidbody damped its joints, and FAR's water model takes
        //   that off: a 168-part ship of armour panels (a 0.15 t panel jointed to 14 t ones) shook apart within a second
        //   of floating free, 25% more each step, the water's own forces on the shaking parts a few kN.
        // The vessel's momentum and angular momentum change by the water's forces alone
        private Rigidbody[] loadRb = new Rigidbody[8];
        private Vector3[] loadF = new Vector3[8], loadT = new Vector3[8];
        private readonly Dictionary<Rigidbody, int> loadIndex = new Dictionary<Rigidbody, int>();
        private void VesselLoads(Vessel vessel)
        {
            double share = Math.Min(1, PartHydrodynamics.RigidLoads), damp = Math.Min(1, PartHydrodynamics.JointDamping);
            if (share <= 0 && damp <= 0 || vessel == null || vessel.parts.Count < 2)
                return;
            long t0 = Stopwatch.GetTimestamp();
            loadIndex.Clear();
            int n = 0;
            double m = 0;
            Vector3d c = Vector3d.zero, vv = Vector3d.zero;
            foreach (Part p in vessel.parts)
            {
                Rigidbody rb = p.rb;
                if (rb == null || loadIndex.ContainsKey(rb))
                    continue;
                if (n == loadRb.Length)
                {
                    Array.Resize(ref loadRb, 2 * n);
                    Array.Resize(ref loadF, 2 * n);
                    Array.Resize(ref loadT, 2 * n);
                }
                loadIndex[rb] = n;
                loadRb[n] = rb;
                loadF[n] = loadT[n] = Vector3.zero;
                n++;
                float pm = rb.mass;
                m += pm;
                c += (Vector3d)rb.worldCenterOfMass * pm;
                vv += (Vector3d)rb.velocity * pm;
            }
            if (n < 2 || m <= 0)
                return;
            c /= m;
            vv /= m;
            // what the wet parts were given (kN, kN m about their rigidbody's CoM), by rigidbody; the sum and its moment
            Vector3d f = Vector3d.zero, t = Vector3d.zero;
            if (share > 0)
                foreach (PartHydrodynamics hd in wet)
                {
                    Rigidbody rb = hd.part.rb;
                    if (rb == null || !loadIndex.TryGetValue(rb, out int i))
                        continue;
                    Vector3 fi = hd.LastHydrostaticForce, ti = hd.LastHydrostaticTorque;
                    loadF[i] += fi;
                    loadT[i] += ti;
                    f += (Vector3d)fi;
                    t += Vector3d.Cross((Vector3d)rb.worldCenterOfMass - c, (Vector3d)fi) + (Vector3d)ti;
                }
            // the vessel's inertia about c (symmetric) and its angular momentum about it: each part's mass moving past
            // it and its own spin through its inertia
            double ixx = 0, iyy = 0, izz = 0, ixy = 0, ixz = 0, iyz = 0, lx = 0, ly = 0, lz = 0;
            for (int i = 0; i < n; i++)
            {
                Rigidbody rb = loadRb[i];
                double pm = rb.mass;
                Vector3d r = (Vector3d)rb.worldCenterOfMass - c, u = (Vector3d)rb.velocity - vv;
                lx += pm * (r.y * u.z - r.z * u.y);
                ly += pm * (r.z * u.x - r.x * u.z);
                lz += pm * (r.x * u.y - r.y * u.x);
                double rr = r.x * r.x + r.y * r.y + r.z * r.z;
                ixx += pm * (rr - r.x * r.x);
                iyy += pm * (rr - r.y * r.y);
                izz += pm * (rr - r.z * r.z);
                ixy -= pm * r.x * r.y;
                ixz -= pm * r.x * r.z;
                iyz -= pm * r.y * r.z;
                Quaternion q = rb.rotation * rb.inertiaTensorRotation;
                Vector3 it = rb.inertiaTensor, wi = rb.angularVelocity;
                for (int ax = 0; ax < 3; ax++)
                {
                    Vector3 e = q * (ax == 0 ? Vector3.right : ax == 1 ? Vector3.up : Vector3.forward);
                    double k = ax == 0 ? it.x : ax == 1 ? it.y : it.z;
                    double ew = k * Vector3.Dot(e, wi);
                    lx += ew * e.x;
                    ly += ew * e.y;
                    lz += ew * e.z;
                    ixx += k * e.x * e.x;
                    iyy += k * e.y * e.y;
                    izz += k * e.z * e.z;
                    ixy += k * e.x * e.y;
                    ixz += k * e.x * e.z;
                    iyz += k * e.y * e.z;
                }
            }
            // I^-1 by the cofactors of a symmetric I: its spin (I w = L) and the water's turn (I alpha = t)
            double c00 = iyy * izz - iyz * iyz, c01 = ixz * iyz - ixy * izz, c02 = ixy * iyz - ixz * iyy;
            double det = ixx * c00 + ixy * c01 + ixz * c02, tr = ixx + iyy + izz;
            if (!(det > 1e-9 * tr * tr * tr))
                return;
            double c11 = ixx * izz - ixz * ixz, c12 = ixy * ixz - ixx * iyz, c22 = ixx * iyy - ixy * ixy;
            Vector3d Solve3(double x, double y, double z) =>
                new Vector3d((c00 * x + c01 * y + c02 * z) / det, (c01 * x + c11 * y + c12 * z) / det, (c02 * x + c12 * y + c22 * z) / det);
            Vector3d wv = Solve3(lx, ly, lz), alpha = Solve3(t.x, t.y, t.z), a = f / m;
            Vector3 wvf = (Vector3)wv, al = (Vector3)alpha;
            float dampK = (float)(Math.Max(0, damp) / TimeWarp.fixedDeltaTime), sh = (float)Math.Max(0, share);
            for (int i = 0; i < n; i++)
            {
                Rigidbody rb = loadRb[i];
                Vector3d r = (Vector3d)rb.worldCenterOfMass - c;
                float rbMass = rb.mass;
                Vector3 fd = (Vector3)(rbMass * (a + Vector3d.Cross(alpha, r)));
                Vector3 vOff = rb.velocity - (Vector3)(vv + Vector3d.Cross(wv, r)), wOff = rb.angularVelocity - wvf, td = Vector3.zero;
                Quaternion q = rb.rotation * rb.inertiaTensorRotation;
                Vector3 it = rb.inertiaTensor;
                for (int ax = 0; ax < 3; ax++)
                {
                    Vector3 e = q * (ax == 0 ? Vector3.right : ax == 1 ? Vector3.up : Vector3.forward);
                    float k = ax == 0 ? it.x : ax == 1 ? it.y : it.z;
                    td += e * (k * (sh * Vector3.Dot(e, al) - dampK * Vector3.Dot(e, wOff)));
                }
                Vector3 df = (fd - loadF[i]) * sh - vOff * (rbMass * dampK), dt = td - loadT[i] * sh;
                if (df.sqrMagnitude > 0)
                    rb.AddForce(df);
                if (dt.sqrMagnitude > 0)
                    rb.AddTorque(dt);
            }
            PartHydrodynamics.ProfileDampTicks += Stopwatch.GetTimestamp() - t0;
        }

        // a hull's rigid motion: its parts' centre of mass, its velocity, and its spin, the angular momentum about it
        // (each part's mass moving past it and its own spin through its inertia) over the inertia about it; each
        // Rigidbody once (physicsless parts share their parent's)
        private readonly HashSet<Rigidbody> rigidSeen = new HashSet<Rigidbody>();
        private void RigidMotion(List<PartHydrodynamics> parts, out Vector3 vCom, out Vector3 cHull, out Vector3 wHull, out float hullMass)
        {
            Rigidbody r0 = parts[0].part.rb;
            rigidSeen.Clear();
            double m = 0;
            Vector3d c = Vector3d.zero, v = Vector3d.zero;
            foreach (PartHydrodynamics hd in parts)
            {
                Rigidbody rb = hd.part.rb;
                if (!rigidSeen.Add(rb))
                    continue;
                float pm = rb.mass;
                m += pm;
                c += (Vector3d)rb.worldCenterOfMass * pm;
                v += (Vector3d)rb.velocity * pm;
            }
            hullMass = (float)m;
            if (m <= 0 || rigidSeen.Count == 1)
            {
                vCom = r0.velocity;
                cHull = r0.worldCenterOfMass;
                wHull = r0.angularVelocity;
                return;
            }
            c /= m;
            v /= m;
            vCom = (Vector3)v;
            cHull = (Vector3)c;
            // L and I about c (I symmetric)
            double lx = 0, ly = 0, lz = 0, ixx = 0, iyy = 0, izz = 0, ixy = 0, ixz = 0, iyz = 0;
            foreach (Rigidbody rb in rigidSeen)
            {
                double pm = rb.mass;
                Vector3d r = (Vector3d)rb.worldCenterOfMass - c, u = (Vector3d)rb.velocity - v;
                lx += pm * (r.y * u.z - r.z * u.y);
                ly += pm * (r.z * u.x - r.x * u.z);
                lz += pm * (r.x * u.y - r.y * u.x);
                double rr = r.x * r.x + r.y * r.y + r.z * r.z;
                ixx += pm * (rr - r.x * r.x);
                iyy += pm * (rr - r.y * r.y);
                izz += pm * (rr - r.z * r.z);
                ixy -= pm * r.x * r.y;
                ixz -= pm * r.x * r.z;
                iyz -= pm * r.y * r.z;
                // (its own inertia in the world: sum over its principal axes e of k e e^T)
                Quaternion q = rb.rotation * rb.inertiaTensorRotation;
                Vector3 it = rb.inertiaTensor, w = rb.angularVelocity;
                for (int ax = 0; ax < 3; ax++)
                {
                    Vector3 e = q * (ax == 0 ? Vector3.right : ax == 1 ? Vector3.up : Vector3.forward);
                    double k = ax == 0 ? it.x : ax == 1 ? it.y : it.z;
                    double ew = k * Vector3.Dot(e, w);
                    lx += ew * e.x;
                    ly += ew * e.y;
                    lz += ew * e.z;
                    ixx += k * e.x * e.x;
                    iyy += k * e.y * e.y;
                    izz += k * e.z * e.z;
                    ixy += k * e.x * e.y;
                    ixz += k * e.x * e.z;
                    iyz += k * e.y * e.z;
                }
            }
            // I w = L (the cofactors of a symmetric I)
            double c00 = iyy * izz - iyz * iyz, c01 = ixz * iyz - ixy * izz, c02 = ixy * iyz - ixz * iyy;
            double det = ixx * c00 + ixy * c01 + ixz * c02, tr = ixx + iyy + izz;
            if (!(det > 1e-9 * tr * tr * tr))
            {
                wHull = r0.angularVelocity;
                return;
            }
            double c11 = ixx * izz - ixz * ixz, c12 = ixy * ixz - ixx * iyz, c22 = ixx * iyy - ixy * ixy;
            wHull = new Vector3((float)((c00 * lx + c01 * ly + c02 * lz) / det),
                                (float)((c01 * lx + c11 * ly + c12 * lz) / det),
                                (float)((c02 * lx + c12 * ly + c22 * lz) / det));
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
            double sum = 0, vSum = 0, cross = 0, beam = 0, plan = 0;
            for (int k = 0; k < nStrips; k++)
            {
                ref Strip s = ref ss[k];
                if (s.Planform <= 0 || sec[k] <= 0)
                    continue;
                double w = s.Ma * dx * sec[k];
                sum += w;
                plan += s.Planform * sec[k];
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
            double before = 0, planBefore = 0, hullMass = 0;
            bool continued = false;
            foreach (PartHydrodynamics hd in parts)
            {
                if (now - hd.EntryTime < 3 * dt + 1e-6)
                {
                    if (hd.EntryMa > before)
                    {
                        before = hd.EntryMa;
                        planBefore = hd.EntryPlan;
                    }
                    continued = true;
                }
                hd.EntryMa = ma;
                hd.EntryPlan = plan;
                hd.EntryTime = now;
                hullMass += hd.part.rb.mass * 1000.0;
            }
            mass = Math.Min(mass, hullMass);
            double vh = sum > 0 ? vSum / sum : 0;
            if (EntryDebug)
                FARLogger.Info($"[entry] t {now:F3} sum {sum:F0} ma {ma:F0} before {before:F0} cont {continued} vh {vh:F2} cross {cross:F0} " +
                               $"mass {mass:F0} len {wettedLength:F2} beam {beam:F2} U {U:F2}");
            // (only the water newly wetted: m_a as the strips have it turns with their axis, the flow's, which at rest
            // is any way at all; a 50 m ship's strips turned across it at 0.1 m/s read as 4,000 t newly set moving,
            // 25 MN in a step. What it was a step ago, as large as its planform then would have it: m_a goes as the
            // planform to the 3/2)
            if (continued && plan > 0)
                before = Math.Max(before, ma * Math.Pow(Math.Min(1, planBefore / plan), 1.5));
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
            hull.WlBeam = 0;
            for (int k = 0; k < nStrips; k++)
                if (wlHi[k] > wlLo[k])
                    hull.WlBeam = Math.Max(hull.WlBeam, wlHi[k] - wlLo[k]);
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
            // (the displacement model's share this step, DisplacementForm's: the strips' steady load faded by it)
            double steadyFade = Math.Max(0, Math.Min(1, 1 - hull.PlaningWeight));
            // the first wake's line, lagged: the water reaching the afterbody left the step the time it takes to run along
            // the hull ago (and the strips' binning moves where a run ends by a strip from step to step)
            double now = Planetarium.GetUniversalTime(), dtWake = now - hull.WakeTime;
            double lag = 1 - Math.Exp(-Math.Max(0, dtWake) / Math.Max(0.02, wettedLength / Math.Max(1, U)));
            bool firstWake = true, wakeSeen = false;
            // (each jump's steady share: from the speed along the flow alone, V's U n.x)
            double maPrevV = 0, maVPeak = 0, stiffness = 0, maPrevVs = 0, maPrevWakeS = 0, widthPeak = 0, maVLast = 0;
            double smoothRecede = Math.Sin(PartHydrodynamics.SmoothRecedeDeg * Math.PI / 180);
            bool sepSeen = false;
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
                    maPrevV = maVPeak = maPrevVs = widthPeak = maVLast = 0;
                    sepSeen = false;
                    runStart = wakeFrom = -1;
                    continue;
                }
                // (its section: Sections above)
                double ma = s.Ma;
                double maV = ma * s.V;
                maVPeak = Math.Max(maVPeak, maV);
                widthPeak = Math.Max(widthPeak, s.Width);
                double keep = 1 - PartHydrodynamics.SeparationDrop;
                // (a smooth decline: see SeparationDrop. Past a step m_a V falls at once, the 57-B-5's by 59% of its peak in
                // a strip at C_V 5, its afterbody as wide; a warped run's eases, NSS C1's 4 - 12% of its peak a strip)
                bool smooth = !sepSeen && s.V > -U * smoothRecede && s.Width >= keep * widthPeak &&
                              maV >= maVLast - PartHydrodynamics.SmoothStripDrop * maVPeak;
                maVLast = maV;
                s.Separated = maVPeak > 0 && maV < keep * maVPeak && !smooth;
                // (a step: see StepRise. The planing model's, the strip ahead at the surface)
                if (!s.Separated && PartHydrodynamics.StepRise > 0 && runStart > k + 1 && wakeFrom < 0 && steadyFade < 0.5 &&
                    top[k + 1] <= 1e-4f)
                {
                    double slope = Math.Max(0, (bottom[k + 1] - bottom[runStart]) / ((runStart - k - 1) * dx));
                    double line = bottom[k + 1] + PartHydrodynamics.WakeSlope * slope * dx;
                    if (bottom[k] < line - Math.Max(PartHydrodynamics.StepRise * widthPeak, smoothRecede * dx))
                        s.Separated = true;
                }
                sepSeen |= s.Separated;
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
                // (a displacement hull: its crossflow drag on the strip's motion past what its speed alone gives, the
                // water's damping; the steady part, a planing bottom's, faded out with the planing model's weight)
                double vMoving = s.V - steadyFade * vSteady;
                if (s.Separated && wakeFrom >= 0)
                {
                    // (a rising wake up to the level water's surface only: the hollow closed, its water level and still
                    // again, none of it thrown up above the surface onto the hull behind)
                    float zw = wakeDepth + (wakeFrom - k) * dx * wakeSlope;
                    float rise = zw > 0 ? wakeSlope : 0;
                    zw = Math.Max(0, zw);
                    s.WakeDepth = zw;
                    // reaching below the wake: wetted again by its water, which moves at the wake's slope; as much of the
                    // section as is below the line (its wetted width that share, its added mass the square)
                    float reach = Mathf.Clamp01((bottom[k] - zw) / Math.Max(1e-3f, bottom[k] - top[k]));
                    double vRel = s.V - U * rise;
                    if (reach > 0 && vRel > 0)
                    {
                        s.Separated = false;
                        double maW = ma * reach * reach;
                        s.Jump = U * (maW * vRel - maPrevWake);
                        maPrevWake = maW * vRel;
                        double vRelS = Math.Max(0, vSteady - U * rise);
                        s.JumpSteady = U * (maW * vRelS - maPrevWakeS);
                        maPrevWakeS = maW * vRelS;
                        stiffness = Math.Max(stiffness, U * maW);
                        // (a push into the wake's water only, as ever: its steady part faded as the attached strips')
                        double vRelC = Math.Max(0, vRel - steadyFade * vRelS);
                        double fw = 0.5 * cdIn * Taper(vRelC) * rho * s.Width * reach * dx * vRelC * vRelC;
                        stiffness += cdIn * rho * s.Width * reach * dx * vRelC;
                        s.Load = s.Crossflow = fw;
                        double vRelCs = (1 - steadyFade) * vRelS;
                        s.Steady = s.SteadyCross = 0.5 * cdIn * Taper(vRelCs) * rho * s.Width * reach * dx * vRelCs * vRelCs;
                        continue;
                    }
                    maPrevWake = maPrevWakeS = 0;
                }
                if (s.Separated)
                {
                    // in the wake: friction and hydrostatics only, and a push into the water. Above a wake's line (the
                    // hollow behind a step, the run's water falling away below it) only its heave's and pitch's, none from
                    // its speed alone: that took the 57-B-5's afterbody, clear of the water, ~320 N of push at C_V 4, 1 - 2 m
                    // aft of its C.G. (~460 N m bow down; its free trim 1.3 deg below TN 716's)
                    double vPush = s.WakeDepth >= 0 && PartHydrodynamics.WakeSteadyPush < 1
                        ? vMoving - (1 - PartHydrodynamics.WakeSteadyPush) * (1 - steadyFade) * vSteady : vMoving;
                    if (vPush > 0)
                    {
                        double fin = 0.5 * cdIn * Taper(vPush) * rho * s.Width * dx * vPush * vPush;
                        stiffness += cdIn * rho * s.Width * dx * vPush;
                        s.Load = s.Crossflow = fin;
                    }
                    double vPushS = (s.WakeDepth >= 0 ? Math.Min(1, PartHydrodynamics.WakeSteadyPush) : 1) * (1 - steadyFade) * vSteady;
                    if (vPushS > 0)
                        s.Steady = s.SteadyCross = 0.5 * cdIn * Taper(vPushS) * rho * s.Width * dx * vPushS * vPushS;
                    continue;
                }
                s.Jump = U * (maV - maPrevV);
                maPrevV = maV;
                s.JumpSteady = U * (ma * vSteady - maPrevVs);
                maPrevVs = ma * vSteady;
                stiffness = Math.Max(stiffness, U * ma);
                double cd = vMoving > 0 ? cdIn : cdOut;
                double fcf = 0.5 * cd * Taper(vMoving) * rho * s.Width * dx * vMoving * Math.Abs(vMoving);
                stiffness += cd * rho * s.Width * dx * Math.Abs(vMoving);
                s.Load = s.Crossflow = fcf;
                double vMovingS = (1 - steadyFade) * vSteady;
                s.Steady = s.SteadyCross = 0.5 * (vMovingS > 0 ? cdIn : cdOut) * Taper(vMovingS) * rho * s.Width * dx * vMovingS * Math.Abs(vMovingS);
            }

            if (!wakeSeen)
                hull.WakeX = double.NaN;

            // each wetted run (from its spray root aft to where the flow leaves): each jump spread aft over the rest of the
            // run with the flat-plate loading, and (RunLoading) of the steady jumps the run's whole spread so from its spray
            // root instead
            double w = Math.Max(0, Math.Min(1, PartHydrodynamics.RunLoading));
            for (int k = 0; k < nStrips; k++)
                ss[k].RunEnd = -1;
            for (int k = nStrips - 1; k >= 0; k--)
            {
                if (ss[k].Planform <= 0 || ss[k].Separated || k + 1 < nStrips && ss[k + 1].Planform > 0 && !ss[k + 1].Separated)
                    continue;
                int end = k;
                while (end - 1 >= 0 && ss[end - 1].Planform > 0 && !ss[end - 1].Separated)
                    end--;
                // (the jumps from the hull's heave and pitch rate stay where they are: the water's damping. The steady
                // ones, its speed's alone, are a planing bottom's lift: a displacement hull's only as much as the planing
                // model has of it. A ship at Fn 0.17 took ~10 MN of it, all up (the run's pressure recovery aft is no
                // planing model's), and heeled 1 deg that pushed it sideways ~170 kN: it crabbed 5 deg)
                double total = 0;
                for (int i = k; i >= end; i--)
                {
                    total += (1 - steadyFade) * Math.Max(0, ss[i].JumpSteady);
                    ss[i].RunEnd = end;
                }
                WhiskerSpray(ss, k, end, U, rho, xHat, 1 - steadyFade, dx);
                for (int i = k; i >= end; i--)
                {
                    double steady = (1 - steadyFade) * Math.Max(0, ss[i].JumpSteady);
                    double jump = ss[i].Jump - ss[i].JumpSteady + (1 - w) * steady;
                    if (jump == 0)
                        continue;
                    int span = i - end + 1;
                    // (each strip's x0 the one before's x1: its PlateLoad kept)
                    double load0 = PlateLoad(0);
                    for (int j = i; j >= end; j--)
                    {
                        double x1 = (double)(i - j + 1) / span, load1 = PlateLoad(x1), plate = (load1 - load0) / (Math.PI / 2);
                        load0 = load1;
                        ss[j].Load += jump * plate;
                        ss[j].Steady += (1 - w) * steady * plate;
                    }
                }
                if (w <= 0 || total == 0)
                    continue;
                int runSpan = k - end + 1;
                // (the plate's leading edge: where the run's steady jumps (the calm water's widths) reach RunLeadingShare
                // of their total, in strips from its spray root, fractional; the plate from there to where the flow leaves)
                double s0 = 0, lead = PartHydrodynamics.RunLeadingShare;
                // (a warped run, its deadrise falling to its trailing edge: the plate from where its jumps reach WarpLeadShare
                // of their total, the more as its forward fifth's tan(deadrise) is over its aftmost fifth's, from WarpFrom
                // to WarpFull times)
                if (PartHydrodynamics.WarpLeadShare > 0 && PartHydrodynamics.WarpFull > PartHydrodynamics.WarpFrom)
                {
                    int nFifth = Math.Max(1, (int)Math.Round(0.2 * runSpan));
                    double latA = 0, downA = 0, latF = 0, downF = 0;
                    for (int i = 0; i < nFifth && end + i <= k; i++)
                    {
                        latA += ss[end + i].LatSum;
                        downA += ss[end + i].DownSum;
                        latF += ss[k - i].LatSum;
                        downF += ss[k - i].DownSum;
                    }
                    if (downA > 0 && downF > 0 && latA > 1e-3 * downA)
                    {
                        double ratio = latF / downF / (latA / downA);
                        double x = Math.Max(0, Math.Min(1, (ratio - PartHydrodynamics.WarpFrom) / (PartHydrodynamics.WarpFull - PartHydrodynamics.WarpFrom)));
                        lead = Math.Max(lead, PartHydrodynamics.WarpLeadShare * x * x * (3 - 2 * x));
                    }
                }
                if (lead > 0)
                {
                    double cum = 0, target = lead * total;
                    for (int i = k; i >= end; i--)
                    {
                        double st = (1 - steadyFade) * Math.Max(0, ss[i].JumpSteady);
                        if (st > 0 && cum + st >= target)
                        {
                            s0 = Math.Max(s0, k - i + (target - cum) / st);
                            break;
                        }
                        cum += st;
                    }
                }
                double chord = Math.Max(1e-3, runSpan - s0);
                double plate0 = PlateLoad((0 - s0) / chord);
                for (int j = k; j >= end; j--)
                {
                    double x1 = (k - j + 1 - s0) / chord, plate1 = PlateLoad(x1);
                    double add = w * total * (plate1 - plate0) / (Math.PI / 2);
                    plate0 = plate1;
                    ss[j].Load += add;
                    ss[j].Steady += add;
                }
            }
            return stiffness;
        }

        // the whisker spray of a run from strip k (its spray root) aft to end (PartHydrodynamics.WhiskerSpray): its drag
        // on the strip at the sheet's centroid (the triangle from the stagnation line's keel point to the chine, between
        // it and the spray's edge: (cot a + cot 2a) / 3 of the way to where the stagnation line meets the chine), times
        // share (the planing model's)
        private static void WhiskerSpray(Strip[] ss, int k, int end, double U, double rho, Vector3 xHat, double share, float dx)
        {
            // (not a run wetted by a wake's water behind a step: its root under the forebody's spray)
            if (PartHydrodynamics.WhiskerSpray <= 0 || share <= 0 || U <= 0 || ss[k].WakeDepth >= 0)
                return;
            // (b the widest wetted width with the water piled up beside it (PileUpWetting; the calm water's without it),
            // the stagnation line meeting the chine where it first reaches near that (where the calm water's reaches 2/pi
            // of it without the piled-up widths))
            bool piled = false;
            double b = 0;
            for (int i = k; i >= end; i--)
            {
                piled |= ss[i].RimPlan > 0;
                b = Math.Max(b, PiledWidth(ss[i], dx));
            }
            int c = end;
            for (int i = k; i >= end; i--)
                if (piled ? PiledWidth(ss[i], dx) >= 0.97 * b : ss[i].Width >= 2 / Math.PI * b)
                {
                    c = i;
                    break;
                }
            // (trim and deadrise there: planform-weighted over a tenth of the run each way)
            int half = Math.Max(1, (k - end + 1) / 10);
            double d = 0, pw = 0, lat = 0, down = 0;
            for (int i = Math.Min(k, c + half); i >= Math.Max(end, c - half); i--)
            {
                d += Vector3.Dot(xHat, ss[i].Normal) * ss[i].Planform;
                pw += ss[i].Planform;
                lat += ss[i].LatSum;
                down += ss[i].DownSum;
            }
            if (pw <= 0 || down <= 0 || b <= 0)
                return;
            d /= pw;
            double tanBeta = lat / down;
            if (d <= 0 || d >= 1 || tanBeta < 1e-3)
                return;
            double tanTau = d / Math.Sqrt(1 - d * d);
            double a = Math.Atan(Math.PI * tanTau / (2 * tanBeta));
            if (a >= Math.PI / 4)
                return;
            double s2 = Math.Sin(2 * a), c2 = Math.Cos(2 * a);
            double area = b * b * Math.Sqrt(1 + tanBeta * tanBeta) / (4 * s2);
            double re = Math.Max(1e5, U * (b / 2) / s2 / KinematicViscosity);
            double lg = Math.Log10(re) - 2;
            double drag = share * PartHydrodynamics.WhiskerSpray * 0.5 * rho * U * U * (0.075 / (lg * lg)) * area * c2;
            double ta = Math.Tan(a);
            double frac = (1 / ta + (1 - ta * ta) / (2 * ta)) / 3 * ta;   // ((cot a + cot 2a) / 3) / cot a
            int j = k - (int)Math.Round((k - c) * frac);
            ss[Math.Max(end, Math.Min(k, j))].Spray += drag;
        }

        // a strip's wetted width with the water piled up beside it (PartHydrodynamics.PileUpWetting): the calm water's and
        // the bottom above it the piled-up water wets, its planform over the strip's length (one copy of it, as friction
        // counts the bottom)
        private static double PiledWidth(in Strip s, float dx)
        {
            double dup = s.Planform > 0 ? Math.Min(1, s.Width * dx / s.Planform) : 1;
            return s.Width + dup * s.RimPlan / dx;
        }

        // a wet strip's section: its normal, point, wetted width, velocity into the water and added mass
        private static void Section(ref Strip s, double ka)
        {
            s.Normal = s.NormalSum.normalized;
            s.Point = s.CentroidSum / (float)s.Planform;
            // wetted widths: the merged lateral spans (copies and inner faces overlap, separate hulls don't)
            MergeSpans(s.SpanLo, s.SpanHi, s.SpanCount, out double width, out double sumHalfWidth2);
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

        // a strip's limiter (Limited): its load's steady share kept, the rest (from the hull's heave and pitch) scaled by the
        // hull's (1 unlimited); its momentum and crossflow shares each so
        private static void Limited(in Strip s, double limiter, out double momentum, out double crossflow)
        {
            momentum = s.Load - s.Crossflow;
            crossflow = s.Crossflow;
            if (limiter >= 1)
                return;
            double ms = s.Steady - s.SteadyCross;
            momentum = ms + limiter * (momentum - ms);
            crossflow = s.SteadyCross + limiter * (crossflow - s.SteadyCross);
        }

        private static void ResetStrip(ref Strip s)
        {
            float[] spanLo = s.SpanLo ?? new float[16], spanHi = s.SpanHi ?? new float[16];
            Share[] shares = s.Shares ?? new Share[2];
            s = default;
            s.SpanLo = spanLo;
            s.SpanHi = spanHi;
            s.Shares = shares;
        }

        // a force (fx, fy, fz) at a point added to a part's force and its moment about the part's CoM (plain floats)
        private static void AddAt(ref Vector3 force, ref Vector3 moment, float fx, float fy, float fz, in Vector3 at, in Vector3 com)
        {
            float rx = at.x - com.x, ry = at.y - com.y, rz = at.z - com.z;
            force.x += fx;
            force.y += fy;
            force.z += fz;
            moment.x += ry * fz - rz * fy;
            moment.y += rz * fx - rx * fz;
            moment.z += rx * fy - ry * fx;
        }

        // a facing piece of a strip (planform: its area projected on the water plane), and its part's share of it; its
        // span (lo to hi) shrunk about its middle to a share of it (a face part way into a strip)
        private static void AddPiece(ref Strip st, in Piece pc, double planform, float lo, float hi, float share)
        {
            float pf = (float)planform;
            st.Planform += planform;
            st.NormalSum.x += pc.N.x * pf;
            st.NormalSum.y += pc.N.y * pf;
            st.NormalSum.z += pc.N.z * pf;
            float cx = pc.Centroid.x * pf, cy = pc.Centroid.y * pf, cz = pc.Centroid.z * pf;
            st.CentroidSum.x += cx;
            st.CentroidSum.y += cy;
            st.CentroidSum.z += cz;
            st.VelocitySum.x += pc.V.x * pf;
            st.VelocitySum.y += pc.V.y * pf;
            st.VelocitySum.z += pc.V.z * pf;
            ref Share sh = ref ShareOf(ref st, pc.Part);
            sh.Planform += planform;
            sh.CentroidSum.x += cx;
            sh.CentroidSum.y += cy;
            sh.CentroidSum.z += cz;
            if (share < 1)
            {
                float mid = (lo + hi) / 2, half = (hi - lo) / 2 * share;
                lo = mid - half;
                hi = mid + half;
            }
            int n = st.SpanCount;
            if (n == st.SpanLo.Length)
            {
                Array.Resize(ref st.SpanLo, 2 * n);
                Array.Resize(ref st.SpanHi, 2 * n);
            }
            st.SpanLo[n] = lo;
            st.SpanHi[n] = hi;
            st.SpanCount = n + 1;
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

        // spans (lo[i] to hi[i], from on, short of to) put in order of their starts: a quicksort on the floats, the
        // short runs by insertion (a strip's pieces by the hundred, every strip each step: a List's Sort calls a
        // comparer for each pair). Spans starting alike in any order: their union is the same
        private static void SortSpans(float[] lo, float[] hi, int from, int to)
        {
            while (to - from > 12)
            {
                // (the pivot: the middle of the first, the middle and the last)
                float a = lo[from], b = lo[(from + to) >> 1], c = lo[to - 1];
                float p = a < b ? (b < c ? b : a < c ? c : a) : (a < c ? a : b < c ? c : b);
                int i = from, j = to - 1;
                while (i <= j)
                {
                    while (lo[i] < p)
                        i++;
                    while (lo[j] > p)
                        j--;
                    if (i > j)
                        break;
                    float tl = lo[i], th = hi[i];
                    lo[i] = lo[j];
                    hi[i] = hi[j];
                    lo[j] = tl;
                    hi[j] = th;
                    i++;
                    j--;
                }
                // (the shorter side now, the longer one next: the depth stays small)
                if (j + 1 - from < to - i)
                {
                    SortSpans(lo, hi, from, j + 1);
                    from = i;
                }
                else
                {
                    SortSpans(lo, hi, i, to);
                    to = j + 1;
                }
            }
            for (int i = from + 1; i < to; i++)
            {
                float tl = lo[i], th = hi[i];
                int j = i;
                for (; j > from && lo[j - 1] > tl; j--)
                {
                    lo[j] = lo[j - 1];
                    hi[j] = hi[j - 1];
                }
                lo[j] = tl;
                hi[j] = th;
            }
        }

        // total width of the union of a strip's spans, and the sum of each merged run's half-width squared (added mass
        // per length)
        private static void MergeSpans(float[] spanLo, float[] spanHi, int count, out double width, out double sumHalfWidth2)
        {
            width = sumHalfWidth2 = 0;
            if (count == 0)
                return;
            SortSpans(spanLo, spanHi, 0, count);
            float lo = spanLo[0], hi = spanHi[0];
            for (int i = 1; i <= count; i++)
            {
                if (i < count && spanLo[i] <= hi + 0.01f)
                {
                    if (spanHi[i] > hi)
                        hi = spanHi[i];
                    continue;
                }
                double w = hi - lo;
                width += w;
                sumHalfWidth2 += w * w / 4;
                if (i < count)
                {
                    lo = spanLo[i];
                    hi = spanHi[i];
                }
            }
        }

        // integral of sqrt((1-x)/x) from 0 to x
        private static double PlateLoad(double x)
        {
            x = Math.Max(0, Math.Min(1, x));
            return Math.Sqrt(x * (1 - x)) + Math.Asin(Math.Sqrt(x));
        }

        // a polygon in the hull's frame cut at x = at (Sutherland-Hodgman both ways at once): its part at or below it, and
        // its part at or above it (their room ensured)
        private static void SplitAt(FramePoly poly, FramePoly below, FramePoly above, float at)
        {
            int n = poly.N, nb = 0, na = 0;
            float[] px = poly.X, py = poly.Y, pz = poly.Z, bx = below.X, by = below.Y, bz = below.Z, ax = above.X, ay = above.Y, az = above.Z;
            for (int i = 0; i < n; i++)
            {
                int j = i + 1 < n ? i + 1 : 0;
                float dp = px[i] - at, dq = px[j] - at;
                if (dp <= 0)
                {
                    bx[nb] = px[i];
                    by[nb] = py[i];
                    bz[nb++] = pz[i];
                }
                if (dp >= 0)
                {
                    ax[na] = px[i];
                    ay[na] = py[i];
                    az[na++] = pz[i];
                }
                bool crossBelow = dp <= 0 != dq <= 0, crossAbove = dp >= 0 != dq >= 0;
                if (crossBelow || crossAbove)
                {
                    float t = dp / (dp - dq);
                    float lx = px[i] + (px[j] - px[i]) * t, ly = py[i] + (py[j] - py[i]) * t, lz = pz[i] + (pz[j] - pz[i]) * t;
                    if (crossBelow)
                    {
                        bx[nb] = lx;
                        by[nb] = ly;
                        bz[nb++] = lz;
                    }
                    if (crossAbove)
                    {
                        ax[na] = lx;
                        ay[na] = ly;
                        az[na++] = lz;
                    }
                }
            }
            below.N = nb;
            above.N = na;
        }
    }
}
