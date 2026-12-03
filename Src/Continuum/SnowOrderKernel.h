// Shared by the DirectCompute and Metal snow kernels.
R"SHADER(
{
    uint cell = tid.x;
    if (cell >= (uint)(PI(constants, 1) * PI(constants, 2) * PI(constants, 3)))
    {
        return;
    }
    uint head = ReadUInt(b2, cell);
    const uint end = 0xffffffffu;
    if (head == end)
    {
        return;
    }
    // Atomic insertion can interleave warps. Order the list before floating-point grid reductions.
    uint varying = 0;
    bool descending = true;
    uint previous = head;
    for (uint p = ReadUInt(b3, head); p != end; p = ReadUInt(b3, p))
    {
        varying |= p ^ head;
        descending = descending && previous > p;
        previous = p;
    }
    if (descending)
    {
        return;
    }
    // Stable radix partitions visit only the bits that differ within this cell.
    while (varying != 0)
    {
        uint bit = varying & (0u - varying);
        varying ^= bit;
        uint first[2] = { end, end };
        uint last[2] = { end, end };
        uint p = head;
        while (p != end)
        {
            uint following = ReadUInt(b3, p);
            uint digit = (p & bit) == 0 ? 0u : 1u;
            if (last[digit] == end)
            {
                first[digit] = p;
            }
            else
            {
                WriteUInt(b3, last[digit], p);
            }
            last[digit] = p;
            p = following;
        }
        WriteUInt(b3, last[1], first[0]);
        WriteUInt(b3, last[0], end);
        head = first[1];
    }
    WriteUInt(b2, cell, head);
}
)SHADER"
