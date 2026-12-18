/*
Ferram Aerospace Research v0.17.0.0 "Maxwell"
=========================
Aerodynamics model for Kerbal Space Program

Copyright 2022, Michael Ferrara, aka Ferram4

   This file is part of Ferram Aerospace Research.

   Ferram Aerospace Research is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   Ferram Aerospace Research is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with Ferram Aerospace Research.  If not, see <http://www.gnu.org/licenses/>.

   Serious thanks:		a.g., for tons of bugfixes and code-refactorings
				stupid_chris, for the RealChuteLite implementation
            			Taverius, for correcting a ton of incorrect values
				Tetryds, for finding lots of bugs and issues and not letting me get away with them, and work on example crafts
            			sarbian, for refactoring code for working with MechJeb, and the Module Manager updates
            			ialdabaoth (who is awesome), who originally created Module Manager
                        	Regex, for adding RPM support
				DaMichel, for some ferramGraph updates and some control surface-related features
            			Duxwing, for copy editing the readme

   CompatibilityChecker by Majiir, BSD 2-clause http://opensource.org/licenses/BSD-2-Clause

   Part.cfg changes powered by sarbian & ialdabaoth's ModuleManager plugin; used with permission
	http://forum.kerbalspaceprogram.com/threads/55219

   ModularFLightIntegrator by Sarbian, Starwaster and Ferram4, MIT: http://opensource.org/licenses/MIT
	http://forum.kerbalspaceprogram.com/threads/118088

   Toolbar integration powered by blizzy78's Toolbar plugin; used with permission
	http://forum.kerbalspaceprogram.com/threads/60863
 */

using System;
using System.Collections.Generic;
using FerramAerospaceResearch.Geometry;
using UnityEngine;

namespace FerramAerospaceResearch.FARPartGeometry
{
    /// <summary>A part's standing in a claim on a voxel (VoxelChunk.SetPart): its priority, and its place in the vessel's part list</summary>
    internal readonly struct VoxelOwnerRank
    {
        public static readonly VoxelOwnerRank None = new VoxelOwnerRank(int.MinValue, int.MaxValue);

        public readonly int Priority;
        public readonly int Order;
        // a wing panel (a control surface too): its claim on a voxel another part owns is kept (PartSizePair.wing)
        public readonly bool Wing;

        public VoxelOwnerRank(int priority, int order, bool wing = false)
        {
            Priority = priority;
            Order = order;
            Wing = wing;
        }
    }

    internal class VoxelChunk
    {
        private readonly PartSizePair[] voxelPoints;
        private Dictionary<Part, VoxelOwnerRank> partPriorities;

        /// <summary>8-bit subvoxels (high-res) rather than 4-bit: fixed for the chunk's life.</summary>
        public bool HighRes { get; }

        private double _size;

        private Vector3d lowerCorner;
        private int offset;

        public VoxelChunk(
            double size,
            Vector3d lowerCorner,
            int iOffset,
            int jOffset,
            int kOffset,
            Dictionary<Part, VoxelOwnerRank> partPriorities,
            bool usePartSize256
        )
        {
            _size = size;
            offset = iOffset + 8 * jOffset + 64 * kOffset;
            voxelPoints = new PartSizePair[512];
            HighRes = usePartSize256;
            if (usePartSize256)
                for (int i = 0; i < voxelPoints.Length; i++)
                    voxelPoints[i] = new PartSizePair8Bit();
            else
                for (int i = 0; i < voxelPoints.Length; i++)
                    voxelPoints[i] = new PartSizePair4Bit();


            this.lowerCorner = lowerCorner;
            this.partPriorities = partPriorities;
        }

        // ReSharper disable ParameterHidesMember -> update member values
        public void SetChunk(
            double size,
            Vector3d lowerCorner,
            int iOffset,
            int jOffset,
            int kOffset,
            Dictionary<Part, VoxelOwnerRank> partPriorities
        )
        {
            _size = size;
            offset = iOffset + 8 * jOffset + 64 * kOffset;
            this.lowerCorner = lowerCorner;
            this.partPriorities = partPriorities;
            // ReSharper restore ParameterHidesMember
        }

        public void ClearChunk()
        {
            //_size = 0;
            offset = 0;
            lowerCorner = Vector3d.zero;
            foreach (PartSizePair voxelPoint in voxelPoints)
                voxelPoint.Clear();

            partPriorities = null;
        }

        //Use when locking is unnecessary and only to change size, not part
        public void SetVoxelPointGlobalIndexNoLock(
            int zeroBaseIndex,
            byte location,
            VoxelOrientationPlane plane = VoxelOrientationPlane.FILL_VOXEL
        )
        {
            zeroBaseIndex -= offset;
            voxelPoints[zeroBaseIndex].SetPlaneLocation(plane, location);
        }

        //Use when certain that locking is unnecessary and need to fill the location
        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // public void SetVoxelPointPartOnlyGlobalIndexNoLock(int zeroBaseIndex, Part p)
        // {
        //     zeroBaseIndex -= offset;
        //     SetPart(p, zeroBaseIndex, VoxelOrientationPlane.NONE, 0);
        // }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Global
        // public void SetVoxelPointPartOnlyGlobalIndexNoLock(int i, int j, int k, Part p)
        // {
        //     int index = i + 8 * j + 64 * k - offset;
        //     SetPart(p, index, VoxelOrientationPlane.NONE, 0);
        // }

        //Use when certain that locking is unnecessary and need to fill the location
        public void SetVoxelPointGlobalIndexNoLock(
            int zeroBaseIndex,
            Part p,
            byte location,
            VoxelOrientationPlane plane = VoxelOrientationPlane.FILL_VOXEL
        )
        {
            zeroBaseIndex -= offset;
            SetPart(p, zeroBaseIndex, plane, location);
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Global
        // public void SetVoxelPointGlobalIndexNoLock(
        //     int i,
        //     int j,
        //     int k,
        //     Part p,
        //     byte location,
        //     VoxelOrientationPlane plane = VoxelOrientationPlane.FILL_VOXEL
        // )
        // {
        //     int index = i + 8 * j + 64 * k - offset;
        //     SetPart(p, index, plane, location);
        // }

        //Sets point and ensures that includedParts includes p
        public void SetVoxelPointGlobalIndex(
            int zeroBaseIndex,
            Part p,
            byte location,
            VoxelOrientationPlane plane = VoxelOrientationPlane.FILL_VOXEL
        )
        {
            zeroBaseIndex -= offset;

            lock (voxelPoints)
            {
                SetPart(p, zeroBaseIndex, plane, location);
            }
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Global
        // public void SetVoxelPointGlobalIndex(
        //     int i,
        //     int j,
        //     int k,
        //     Part p,
        //     byte location,
        //     VoxelOrientationPlane plane = VoxelOrientationPlane.FILL_VOXEL
        // )
        // {
        //     int index = i + 8 * j + 64 * k - offset;

        //     lock (voxelPoints)
        //     {
        //         SetPart(p, index, plane, location);
        //     }
        // }

        private void SetPart(Part p, int index, VoxelOrientationPlane plane, byte location)
        {
            PartSizePair pair = voxelPoints[index];
            pair.SetPlaneLocation(plane, location);
            if (p is null)
                return;

            // The voxel goes to the best claim on it, whatever order the claims come in: the shells of different parts
            // are voxelized on different threads, and the first or last writer winning made a voxel two parts share
            // change hands from one voxelization to the next (issue 198)
            Part owner = pair.part;
            if (ReferenceEquals(owner, p))
            {
                if (location > pair.ownerLocation)
                    pair.ownerLocation = location;
                return;
            }

            VoxelOwnerRank rank = Rank(p), ownerRank = owner is null ? VoxelOwnerRank.None : Rank(owner);
            if (owner is null || Outranks(rank, location, ownerRank, pair.ownerLocation))
            {
                // a wing panel losing the voxel keeps its claim on it
                if (!(owner is null) && ownerRank.Wing)
                    ClaimForWing(pair, owner, ownerRank, pair.ownerLocation);
                pair.part = p;
                pair.ownerLocation = location;
            }
            else if (rank.Wing)
            {
                ClaimForWing(pair, p, rank, location);
            }
        }

        /// <summary>
        ///     A wing panel's claim on a voxel another part owns (a hinge or a pad on the panel, thicker in it): the deepest
        ///     claim, then the one earlier in the part list, whatever order they come in. Counted for the panel's exposure
        ///     with FARDebugValues.wingSharedVoxels (VehicleVoxel.DetermineIfPartGetsForcesAndAreas); the voxel's owner and
        ///     the body's shape are as before
        /// </summary>
        private void ClaimForWing(PartSizePair pair, Part wing, VoxelOwnerRank rank, byte location)
        {
            Part held = pair.wing;
            if (ReferenceEquals(held, wing))
            {
                if (location > pair.wingLocation)
                    pair.wingLocation = location;
                return;
            }

            if (held is null || location > pair.wingLocation ||
                location == pair.wingLocation && rank.Order < Rank(held).Order)
            {
                pair.wing = wing;
                pair.wingLocation = location;
            }
        }

        private VoxelOwnerRank Rank(Part p)
        {
            return partPriorities.TryGetValue(p, out VoxelOwnerRank rank) ? rank : VoxelOwnerRank.None;
        }

        /// <summary>
        ///     Whether a claim on a voxel beats another: the part with the higher priority, then the one reaching further
        ///     into the voxel, then the one earlier in the vessel's part list
        /// </summary>
        private static bool Outranks(VoxelOwnerRank a, byte aLocation, VoxelOwnerRank b, byte bLocation)
        {
            if (a.Priority != b.Priority)
                return a.Priority > b.Priority;
            if (aLocation != bLocation)
                return aLocation > bLocation;
            return a.Order < b.Order;
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Global
        // public bool VoxelPointExistsLocalIndex(int zeroBaseIndex)
        // {
        //     return voxelPoints[zeroBaseIndex].GetSize() > 0;
        // }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Global
        // public bool VoxelPointExistsLocalIndex(int i, int j, int k)
        // {
        //     int index = i + 8 * j + 64 * k;
        //     return voxelPoints[index].GetSize() > 0;
        // }

        public bool VoxelPointExistsGlobalIndex(int zeroBaseIndex)
        {
            return voxelPoints[zeroBaseIndex - offset].GetSize() > 0;
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Global
        // public bool VoxelPointExistsGlobalIndex(int i, int j, int k)
        // {
        //     int index = i + 8 * j + 64 * k - offset;
        //     return voxelPoints[index].GetSize() > 0;
        // }


        public Part GetVoxelPartGlobalIndex(int zeroBaseIndex)
        {
            int index = zeroBaseIndex - offset;
            Part p = voxelPoints[index].part;
            return p;
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Global
        // public Part GetVoxelPartGlobalIndex(int i, int j, int k)
        // {
        //     int index = i + 8 * j + 64 * k - offset;
        //     Part p = voxelPoints[index].part;

        //     return p;
        // }

        public PartSizePair GetVoxelPartSizePairGlobalIndex(int zeroBaseIndex)
        {
            int index = zeroBaseIndex - offset;
            return voxelPoints[index];
        }

        // Unused: nothing in FAR calls it (commented out after the test suite's coverage run)
        // // ReSharper disable once UnusedMember.Global
        // public PartSizePair GetVoxelPartSizePairGlobalIndex(int i, int j, int k)
        // {
        //     int index = i + 8 * j + 64 * k - offset;

        //     return voxelPoints[index];
        // }

        public void VisualizeVoxels<T>(
            Matrix4x4 vesselLocalToWorldMatrix,
            PartTint tint,
            DebugVoxelMesh voxelMesh,
            T builder
        ) where T : IDebugVoxelMeshBuilder<DebugVoxel>
        {
            for (int i = 0; i < 8; i++)
                for (int j = 0; j < 8; j++)
                    for (int k = 0; k < 8; k++)
                    {
                        PartSizePair pair = voxelPoints[i + 8 * j + 64 * k];
                        if (pair.part is null)
                            continue;
                        double elementSize = pair.GetSize();
                        if (elementSize > 1)
                            elementSize = 1;

                        elementSize *= _size * 0.5f;
                        var vx =
                            new DebugVoxel(vesselLocalToWorldMatrix.MultiplyPoint3x4(lowerCorner +
                                               new Vector3d(i, j, k) * _size),
                                           (float)elementSize,
                                           tint.GetOrAdd(pair.part));
                        voxelMesh.Add(builder, vx);
                    }
        }
    }

    public enum VoxelOrientationPlane
    {
        NONE = 0,
        X_UP = 1,
        X_DOWN = 2,
        Y_UP = 4,
        Y_DOWN = 8,
        Z_UP = 16,
        Z_DOWN = 32,
        FILL_VOXEL = 64
    }
}
