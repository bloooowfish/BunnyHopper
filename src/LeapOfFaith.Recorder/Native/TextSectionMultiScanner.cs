using System;
using System.Collections.Generic;
using System.Globalization;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace LeapOfFaith.Recorder.Native;

internal static unsafe class TextSectionMultiScanner
{
    public static List<nint> ScanText(nint searchTextBase, nint liveTextBase, int textSize, string signature, int maxMatches)
    {
        var (needle, mask) = ParseSignature(signature);
        var results = new List<nint>(maxMatches);
        if (needle.Length == 0 || textSize < needle.Length || searchTextBase == nint.Zero || liveTextBase == nint.Zero)
            return results;

        int[] badShift = BuildBadCharTable(needle, mask);
        int last = needle.Length - 1;
        int maxOffset = textSize - needle.Length;
        byte* buffer = (byte*)searchTextBase;

        int offset = 0;
        while (offset <= maxOffset && results.Count < maxMatches)
        {
            int pos = last;
            while (needle[pos] == buffer[offset + pos] || mask[pos])
            {
                if (pos == 0)
                {
                    nint copyAddr = searchTextBase + offset;
                    nint liveAddr = liveTextBase + offset;
                    byte insn = Marshal.ReadByte(copyAddr);
                    if (insn == 0xE8 || insn == 0xE9)
                    {
                        int rel = Marshal.ReadInt32(copyAddr, 1);
                        liveAddr = nint.Add(liveAddr, 5 + rel);
                    }
                    results.Add(liveAddr);
                    offset += needle.Length;
                    goto ContinueScan;
                }
                pos--;
            }

            int advance = badShift[buffer[offset + last]];
            offset += advance > 0 ? advance : 1;

        ContinueScan:
            ;
        }

        return results;
    }

    private static (byte[] Needle, bool[] Mask) ParseSignature(string signature)
    {
        string clean = signature.Replace(" ", string.Empty, StringComparison.Ordinal);
        if (clean.Length % 2 != 0)
            throw new ArgumentException("Signature must have an even number of hex characters.", nameof(signature));

        int len = clean.Length / 2;
        byte[] needle = new byte[len];
        bool[] mask = new bool[len];
        for (int i = 0; i < len; i++)
        {
            string pair = clean.Substring(i * 2, 2);
            if (pair == "??" || pair == "**")
            {
                needle[i] = 0;
                mask[i] = true;
            }
            else
            {
                needle[i] = byte.Parse(pair, NumberStyles.AllowHexSpecifier, CultureInfo.InvariantCulture);
                mask[i] = false;
            }
        }
        return (needle, mask);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int[] BuildBadCharTable(byte[] needle, bool[] mask)
    {
        int len = needle.Length;
        int lastWildcard = 0;
        for (int i = 0; i < len; i++)
        {
            if (mask[i])
                lastWildcard = i;
        }

        int defaultShift = Math.Max(1, len - 1 - lastWildcard);
        int[] table = new int[256];
        Array.Fill(table, defaultShift);
        for (int i = 0; i < len - 1; i++)
        {
            if (!mask[i])
                table[needle[i]] = Math.Min(table[needle[i]], len - 1 - i);
        }
        return table;
    }
}
