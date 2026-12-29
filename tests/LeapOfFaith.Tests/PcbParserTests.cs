using System;
using System.Buffers.Binary;
using System.Numerics;
using LeapOfFaith.Core.Geometry;

namespace LeapOfFaith.Tests;

public class PcbParserTests
{
    [Fact]
    public void ParseMeshPcb_ParsesRawAndCompressedVerticesChildNodesAndFlags()
    {
        // Build a synthetic MeshPCB v4 buffer:
        // Header (16B) + Root Node (1 raw tri) -> Child1 (1 compressed tri with Unlandable flag)
        int rootOffset = 16;
        int rootSize = 48 + 3 * 12 + 1 * 12; // 48 + 36 + 12 = 96
        int childOffset = rootOffset + rootSize; // 112
        int childSize = 48 + 3 * 6 + 1 * 12; // 48 + 18 + 12 = 78
        byte[] buf = new byte[childOffset + childSize];
        var span = buf.AsSpan();

        // Header
        BinaryPrimitives.WriteInt32LittleEndian(span.Slice(4, 4), 4); // Version = 4
        BinaryPrimitives.WriteInt32LittleEndian(span.Slice(8, 4), 1);
        BinaryPrimitives.WriteInt32LittleEndian(span.Slice(12, 4), 2);

        // Root node (raw verts)
        BinaryPrimitives.WriteInt32LittleEndian(span.Slice(rootOffset + 0x08, 4), rootSize); // Child1 relative offset
        WriteVec3(span.Slice(rootOffset + 0x10, 12), new Vector3(0f, 0f, 0f));
        WriteVec3(span.Slice(rootOffset + 0x1C, 12), new Vector3(2f, 0f, 2f));
        BinaryPrimitives.WriteUInt16LittleEndian(span.Slice(rootOffset + 0x28, 2), 0); // comp
        BinaryPrimitives.WriteUInt16LittleEndian(span.Slice(rootOffset + 0x2A, 2), 1); // prims
        BinaryPrimitives.WriteUInt16LittleEndian(span.Slice(rootOffset + 0x2C, 2), 3); // raw

        int rRaw = rootOffset + 48;
        WriteVec3(span.Slice(rRaw, 12), new Vector3(0f, 0f, 0f));
        WriteVec3(span.Slice(rRaw + 12, 12), new Vector3(0f, 0f, 2f));
        WriteVec3(span.Slice(rRaw + 24, 12), new Vector3(2f, 0f, 0f));
        int rPrim = rRaw + 36;
        span[rPrim] = 0; span[rPrim + 1] = 1; span[rPrim + 2] = 2;
        BinaryPrimitives.WriteUInt64LittleEndian(span.Slice(rPrim + 4, 8), 0UL);

        // Child node (compressed verts, Unlandable 0x200000)
        WriteVec3(span.Slice(childOffset + 0x10, 12), new Vector3(10f, 5f, 10f));
        WriteVec3(span.Slice(childOffset + 0x1C, 12), new Vector3(20f, 5f, 20f));
        BinaryPrimitives.WriteUInt16LittleEndian(span.Slice(childOffset + 0x28, 2), 3); // comp
        BinaryPrimitives.WriteUInt16LittleEndian(span.Slice(childOffset + 0x2A, 2), 1); // prims
        BinaryPrimitives.WriteUInt16LittleEndian(span.Slice(childOffset + 0x2C, 2), 0); // raw

        int cComp = childOffset + 48;
        // (0,0,0), (0,0,65535), (65535,0,0)
        WriteComp(span.Slice(cComp, 6), 0, 0, 0);
        WriteComp(span.Slice(cComp + 6, 6), 0, 0, 65535);
        WriteComp(span.Slice(cComp + 12, 6), 65535, 0, 0);
        int cPrim = cComp + 18;
        span[cPrim] = 0; span[cPrim + 1] = 1; span[cPrim + 2] = 2;
        BinaryPrimitives.WriteUInt64LittleEndian(span.Slice(cPrim + 4, 8), 0x200000UL);

        var tris = PcbParser.ParseMeshPcb(buf);
        Assert.Equal(2, tris.Count);
        Assert.Equal(ColliderMaterialFlags.None, tris[0].Flags);
        Assert.Equal(new Vector3(0f, 0f, 2f), tris[0].V1);

        Assert.Equal(ColliderMaterialFlags.Unlandable, tris[1].Flags);
        Assert.InRange(tris[1].V0.X, 9.99f, 10.01f);
        Assert.InRange(tris[1].V1.Z, 19.99f, 20.01f);
        Assert.InRange(tris[1].V2.X, 19.99f, 20.01f);
    }

    private static void WriteVec3(Span<byte> dst, Vector3 v)
    {
        BinaryPrimitives.WriteSingleLittleEndian(dst.Slice(0, 4), v.X);
        BinaryPrimitives.WriteSingleLittleEndian(dst.Slice(4, 4), v.Y);
        BinaryPrimitives.WriteSingleLittleEndian(dst.Slice(8, 4), v.Z);
    }

    private static void WriteComp(Span<byte> dst, ushort x, ushort y, ushort z)
    {
        BinaryPrimitives.WriteUInt16LittleEndian(dst.Slice(0, 2), x);
        BinaryPrimitives.WriteUInt16LittleEndian(dst.Slice(2, 2), y);
        BinaryPrimitives.WriteUInt16LittleEndian(dst.Slice(4, 2), z);
    }
}
