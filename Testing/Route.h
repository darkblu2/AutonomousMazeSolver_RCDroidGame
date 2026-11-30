/**
 * Starship Escape | ECE 4180
 * Learned scan orientations and continuous travel stop policy.
 * Formatting/comment pass: preserve the existing GPIO and executable logic.
 */

#pragma once
#include "Maze.h"
// Derived solely from the discovered map. Each gem has a successful read heading.
struct Site {
    int8_t tile = -1;
    uint8_t headings = 0;
};

// Choose a recorded successful RFID orientation, preferring the current heading and then one
// quarter-turn over a U-turn.
inline int headingFor(const Site & s, Direction h) {
    if (s.headings & (1u << h)) return h;
    const int order[] = {1, 3, 2};
    for (int i : order) if (s.headings & (1u << ((h + i) % 4))) return (h + i) % 4;
    return -1;
}
// Continue without a stop only through a verified blank tile, when heading stays
// the same, and no uncollected gem or exit requires sensing. Terrain boundaries,
// turns, goal and unknown terrain terminate a continuous segment.
inline bool passThrough(const Maze & m, int p, Direction h, const Direction * route, int next, int count, uint8_t collected,
    int goal) {
    return p >= 0 && p != goal && m.tiles[p].terrain == BLANK && !(m.gemMask(p) & ~collected) && next < count &&
        route[next] == h && m.open(p, h) && m.tiles[neighbor(p, h)].terrain == BLANK;
}
