using System;
using System.Buffers.Binary;
using System.Collections.Generic;
using System.Numerics;

namespace LeapOfFaith.Core.Geometry;

public readonly record struct StreamedPcbEntry(int MeshId, Vector3 BoundsMin, Vector3 BoundsMax);

/// <summary>
/// Binary parser for FFXIV MeshPCB (.pcb) and list.pcb collision files.
/// </summary>
public static class PcbParser
{
    private const int HeaderSize = 16;
    private const int NodeHeaderSize = 48;
    private const int PrimitiveSize = 12;
    private const int ListHeaderSize = 32;
    private const int ListEntrySize = 32;

    public static List<RawTriangle> ParseMeshPcb(ReadOnlySpan<byte> data)
    {
        var result = new List<RawTriangle>();
        if (data.Length < HeaderSize)
            return result;

        int version = BinaryPrimitives.ReadInt32LittleEndian(data.Slice(4, 4));
        if (version is not (1 or 4))
            return result;

        if (data.Length < HeaderSize + NodeHeaderSize)
            return result;

        ReadNode(data, HeaderSize, result);
        return result;
    }

    public static List<StreamedPcbEntry> ParseStreamedList(ReadOnlySpan<byte> data)
    {
        var entries = new List<StreamedPcbEntry>();
        if (data.Length < ListHeaderSize)
            return entries;

        int numMeshes = BinaryPrimitives.ReadInt32LittleEndian(data.Slice(0, 4));
        if (numMeshes <= 0)
            return entries;

        int offset = ListHeaderSize;
        for (int i = 0; i < numMeshes && offset + ListEntrySize <= data.Length; i++, offset += ListEntrySize)
        {
            int meshId = BinaryPrimitives.ReadInt32LittleEndian(data.Slice(offset, 4));
            var min = ReadVector3(data.Slice(offset + 4, 12));
            var max = ReadVector3(data.Slice(offset + 16, 12));
            entries.Add(new StreamedPcbEntry(meshId, min, max));
        }

        return entries;
    }

    private static void ReadNode(ReadOnlySpan<byte> data, int nodeOffset, List<RawTriangle> output)
    {
        if (nodeOffset < 0 || nodeOffset + NodeHeaderSize > data.Length)
            return;

        int child1Offset = BinaryPrimitives.ReadInt32LittleEndian(data.Slice(nodeOffset + 0x08, 4));
        int child2Offset = BinaryPrimitives.ReadInt32LittleEndian(data.Slice(nodeOffset + 0x0C, 4));
        Vector3 boundsMin = ReadVector3(data.Slice(nodeOffset + 0x10, 12));
        Vector3 boundsMax = ReadVector3(data.Slice(nodeOffset + 0x1C, 12));
        ushort numCompressed = BinaryPrimitives.ReadUInt16LittleEndian(data.Slice(nodeOffset + 0x28, 2));
        ushort numPrims = BinaryPrimitives.ReadUInt16LittleEndian(data.Slice(nodeOffset + 0x2A, 2));
        ushort numRaw = BinaryPrimitives.ReadUInt16LittleEndian(data.Slice(nodeOffset + 0x2C, 2));

        int totalVerts = numRaw + numCompressed;
        int rawOffset = nodeOffset + NodeHeaderSize;
        int compOffset = rawOffset + numRaw * 12;
        int primOffset = compOffset + numCompressed * 6;
        int requiredEnd = primOffset + numPrims * PrimitiveSize;

        if (totalVerts > 0 && numPrims > 0 && requiredEnd <= data.Length)
        {
            Vector3 scale = (boundsMax - boundsMin) / 65535.0f;
            Span<Vector3> verts = totalVerts <= 256
                ? stackalloc Vector3[totalVerts]
                : new Vector3[totalVerts];

            for (int i = 0; i < numRaw; i++)
            {
                verts[i] = ReadVector3(data.Slice(rawOffset + i * 12, 12));
            }

            for (int i = 0; i < numCompressed; i++)
            {
                int p = compOffset + i * 6;
                float vx = BinaryPrimitives.ReadUInt16LittleEndian(data.Slice(p, 2));
                float vy = BinaryPrimitives.ReadUInt16LittleEndian(data.Slice(p + 2, 2));
                float vz = BinaryPrimitives.ReadUInt16LittleEndian(data.Slice(p + 4, 2));
                verts[numRaw + i] = boundsMin + scale * new Vector3(vx, vy, vz);
            }

            for (int i = 0; i < numPrims; i++)
            {
                int p = primOffset + i * PrimitiveSize;
                byte i0 = data[p];
                byte i1 = data[p + 1];
                byte i2 = data[p + 2];
                if (i0 >= totalVerts || i1 >= totalVerts || i2 >= totalVerts)
                    continue;

                ulong mat = BinaryPrimitives.ReadUInt64LittleEndian(data.Slice(p + 4, 8));
                var flags = CollisionTriangle.FromMaterialId(mat);
                output.Add(new RawTriangle(verts[i0], verts[i1], verts[i2], flags));
            }
        }

        if (child1Offset > 0)
            ReadNode(data, nodeOffset + child1Offset, output);
        if (child2Offset > 0)
            ReadNode(data, nodeOffset + child2Offset, output);
    }

    private static Vector3 ReadVector3(ReadOnlySpan<byte> slice) =>
        new(
            BinaryPrimitives.ReadSingleLittleEndian(slice.Slice(0, 4)),
            BinaryPrimitives.ReadSingleLittleEndian(slice.Slice(4, 4)),
            BinaryPrimitives.ReadSingleLittleEndian(slice.Slice(8, 4)));
}
