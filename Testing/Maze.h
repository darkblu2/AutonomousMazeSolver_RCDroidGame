/**
 * Starship Escape | ECE 4180
 * Fixed 5 x 5 maze, flood fill and shortest winning route.
 * Formatting/comment pass: preserve the existing GPIO and executable logic.
 */

#pragma once
#include <stdint.h>
#include <string.h>
// Pure C++ maze logic: no Arduino dependencies, so it can be tested on a PC.
constexpr int R = 5, C = 5, CELLS = R * C, REQUIRED_GEMS = 4, MASKS = 1 << REQUIRED_GEMS;
constexpr int INF = 32767;
enum TerrainType: uint8_t {
    UNKNOWN, BLANK, ICY, BURNING
};
enum WallState: uint8_t {
    UNK, NO_WALL, WALL
};
enum Direction: uint8_t {
    NORTH, EAST, SOUTH, WEST
};
constexpr int dr[4] = {-1, 0, 1, 0}, dc[4] = {0, 1, 0, -1};

// Convert a direction into the reciprocal edge on the neighboring tile.
inline Direction opposite(Direction d) {
    return Direction((d + 2) % 4);
}

// Translate a flattened tile index to row/column, then reject moves outside the grid.
inline int neighbor(int p, Direction d) {
    int r = p / C + dr[d], c = p % C + dc[d];
    return r >= 0 && r < R && c >= 0 && c < C ? r * C + c : -1;
}

// Sensor-learned properties. The gem index is a registry slot, not a PIN digit.
struct Tile {
    WallState walls[4] = {UNK, UNK, UNK, UNK};
    TerrainType terrain = UNKNOWN;
    bool explored = false;
    int8_t gem = -1;
    // index into UID registry, not the digit printed on a tag
};

// Fixed-size grid: each interior physical wall has two matching logical representations.
struct Maze {
    Tile tiles[CELLS];

    // Initialize unknown interior walls and non-traversable exterior boundaries.
    void reset() {
        for (int p = 0; p < CELLS; p++) {
            tiles[p] = Tile{};
            for (int d = 0; d < 4; d++) if (neighbor(p, Direction(d)) < 0) tiles[p].walls[d] = WALL;
        }
    }
    // Exterior entrances/exits are not traversable grid edges. Ignore their sensor reading.
    bool setWall(int p, Direction d, WallState s) {
        if (p < 0 || p >= CELLS || s == UNK) return false;
        int n = neighbor(p, d);
        if (n < 0) return s == WALL;
        WallState a = tiles[p].walls[d], b = tiles[n].walls[opposite(d)];
        if ((a != UNK && a != s) || (b != UNK && b != s)) return false;
        tiles[p].walls[d] = s;
        tiles[n].walls[opposite(d)] = s;
        return true;
    }

    // Only a confirmed opening is traversable; unknown edges are not optimistic shortcuts.
    bool open(int p, Direction d) const {
        return neighbor(p, d) >= 0 && tiles[p].walls[d] == NO_WALL;
    }
    // Multi-source flood fill (BFS) across confirmed openings only.
    void flood(int dist[CELLS], int goal, bool frontier = false) const {
        int q[CELLS], head = 0, tail = 0;
        for (int p = 0; p < CELLS; p++) {
            dist[p] = INF;
            if (frontier ? !tiles[p].explored : p == goal) {
                dist[p] = 0;
                q[tail++] = p;
            }
        }
        while (head < tail) {
            int p = q[head++];
            for (int d = 0; d < 4; d++) {
                int n = neighbor(p, Direction(d));
                if (n >= 0 && open(p, Direction(d)) && dist[n] == INF) {
                    dist[n] = dist[p] + 1;
                    q[tail++] = n;
                }
            }
        }
    }

    // Follow a smaller flood distance; prefer straight movement when multiple choices are
    // equivalent.
    int downhill(int p, Direction heading, const int dist[CELLS]) const {
        const int order[4] = {0, 3, 1, 2};
        // straight first, then left/right, then U-turn
        for (int k : order) {
            Direction d = Direction((heading + k) % 4);
            int n = neighbor(p, d);
            if (open(p, d) && dist[n] < dist[p]) return d;
        }
        return -1;
    }

    // Convert the tile gem index to a bit for the expanded-state BFS.
    uint8_t gemMask(int p) const {
        int g = tiles[p].gem;
        return g >= 0 && g < REQUIRED_GEMS ? uint8_t(1u << g) : 0;
    }
    // BFS on (tile, collected-mask). Shortest number of cell moves that wins.
    // Output is a sequence of absolute directions. Repeated visits are allowed.
    int winningRoute(int start, int goal, uint8_t initialMask, Direction * out, int capacity) const {
        constexpr int N = CELLS * MASKS;
        int16_t prev[N], q[N];
        uint8_t how[N];
        for (int i = 0; i < N; i++) prev[i] = -1;
        int begin = start * MASKS + (initialMask | gemMask(start)), head = 0, tail = 0, end = -1;
        prev[begin] = begin;
        q[tail++] = begin;
        while (head < tail) {
            int s = q[head++], p = s / MASKS, m = s % MASKS;
            if (p == goal && m == MASKS - 1) {
                end = s;
                break;
            }
            for (int d = 0; d < 4; d++) {
                if (!open(p, Direction(d))) continue;
                int n = neighbor(p, Direction(d));
                int ns = n * MASKS + (m | gemMask(n));
                if (prev[ns] != -1) continue;
                prev[ns] = s;
                how[ns] = d;
                q[tail++] = ns;
            }
        }
        if (end < 0) return -1;
        int count = 0;
        for (int s = end; s != begin; s = prev[s]) {
            if (count >= capacity) return -1;
            out[count++] = Direction(how[s]);
        }
        for (int i = 0; i < count / 2; i++) {
            Direction t = out[i];
            out[i] = out[count - 1 - i];
            out[count - 1 - i] = t;
        }
        return count;
    }
};
