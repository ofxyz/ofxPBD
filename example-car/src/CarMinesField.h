#pragma once

#include "CarTerrain.h"
#include "ofMain.h"
#include <glm/glm.hpp>
#include <vector>
#include <random>
#include <algorithm>
#include <cmath>

// Minesweeper-style grid on the terrain mesh — an ode to Curt Johnson (Minesweeper, 1990).

struct car_mines_settings {
    bool  enabled           = true;
    int   gridCells         = 16;     // mine cells per axis (can be < terrain mesh res)
    float extent            = 55.f;   // patch half-size (inside terrain extent)
    int   mineCount         = 28;
    int   flagCount         = 18;     // decorative flags on non-mine cells
    bool  showFlags         = true;
    bool  showCellGrid      = true;
    bool  showAdjacentNums  = false;
    uint32_t seed           = 0x19900401u; // Minesweeper era (1990); 0 = random each rebuild
};

struct MineCell {
    int   ix = 0;
    int   iz = 0;
    bool  isMine     = false;
    bool  hasFlag    = false;
    int   adjMines   = 0;
};

inline glm::vec3 mineCellWorldCenter(int ix, int iz,
                                     const car_mines_settings& m,
                                     const car_terrain_settings& terrain)
{
    const int   n    = glm::clamp(m.gridCells, 4, 64);
    const float step = (2.f * m.extent) / float(n);
    const float x    = -m.extent + (float(ix) + 0.5f) * step;
    const float z    = -m.extent + (float(iz) + 0.5f) * step;
    const float y    = sampleTerrainHeight(x, z, terrain);
    return {x, y, z};
}

class CarMinesField {
public:
    std::vector<MineCell> cells;

    void clear() { cells.clear(); }

    void rebuild(const car_mines_settings& m,
                 const car_terrain_settings& terrain,
                 const std::vector<glm::vec3>& avoidWorldXZ,
                 float avoidRadius = 10.f)
    {
        cells.clear();
        if (!m.enabled) return;

        const int n = glm::clamp(m.gridCells, 4, 48);
        std::mt19937 rng(m.seed ? m.seed
                                : uint32_t(ofGetElapsedTimef() * 1000.f) + 1u);

        auto tooClose = [&](float x, float z) {
            for (const auto& p : avoidWorldXZ) {
                float dx = x - p.x;
                float dz = z - p.z;
                if (dx * dx + dz * dz < avoidRadius * avoidRadius)
                    return true;
            }
            return false;
        };

        std::vector<glm::ivec2> slots;
        slots.reserve(std::size_t((n - 2) * (n - 2)));
        for (int ix = 1; ix < n - 1; ++ix) {
            for (int iz = 1; iz < n - 1; ++iz) {
                glm::vec3 c = mineCellWorldCenter(ix, iz, m, terrain);
                if (!tooClose(c.x, c.z))
                    slots.emplace_back(ix, iz);
            }
        }
        std::shuffle(slots.begin(), slots.end(), rng);

        const int wantMines = glm::clamp(m.mineCount, 0, int(slots.size()));
        std::vector<glm::ivec2> mineSlots(slots.begin(), slots.begin() + wantMines);

        std::vector<bool> isMineGrid(std::size_t(n * n), false);
        auto mark = [&](int ix, int iz) { isMineGrid[std::size_t(ix * n + iz)] = true; };
        auto query = [&](int ix, int iz) -> bool {
            if (ix < 0 || iz < 0 || ix >= n || iz >= n) return false;
            return static_cast<bool>(isMineGrid[std::size_t(ix * n + iz)]);
        };

        for (const auto& s : mineSlots)
            mark(s.x, s.y);

        cells.reserve(std::size_t(n * n));
        for (int ix = 0; ix < n; ++ix) {
            for (int iz = 0; iz < n; ++iz) {
                MineCell c;
                c.ix      = ix;
                c.iz      = iz;
                c.isMine  = query(ix, iz);
                if (!c.isMine) {
                    for (int dx = -1; dx <= 1; ++dx)
                        for (int dz = -1; dz <= 1; ++dz)
                            if (dx || dz)
                                if (query(ix + dx, iz + dz))
                                    ++c.adjMines;
                }
                cells.push_back(c);
            }
        }

        std::vector<glm::ivec2> flagCandidates;
        for (const auto& c : cells) {
            if (!c.isMine && c.adjMines > 0)
                flagCandidates.emplace_back(c.ix, c.iz);
        }
        std::shuffle(flagCandidates.begin(), flagCandidates.end(), rng);
        const int wantFlags = glm::min(m.flagCount, int(flagCandidates.size()));
        for (int i = 0; i < wantFlags; ++i) {
            const auto& f = flagCandidates[std::size_t(i)];
            for (auto& c : cells) {
                if (c.ix == f.x && c.iz == f.y) {
                    c.hasFlag = true;
                    break;
                }
            }
        }
    }

    void draw(const car_mines_settings& m,
              const car_terrain_settings& terrain,
              bool wireframe) const
    {
        if (!m.enabled || cells.empty()) return;

        const int   n    = glm::clamp(m.gridCells, 4, 48);
        const float step = (2.f * m.extent) / float(n);

        ofPushStyle();
        ofEnableDepthTest();
        ofDisableLighting();

        if (m.showCellGrid) {
            ofNoFill();
            ofSetColor(90, 105, 130, wireframe ? 90 : 50);
            ofSetLineWidth(1.f);
            for (int ix = 0; ix <= n; ++ix) {
                float x = -m.extent + step * float(ix);
                float z0 = -m.extent;
                float z1 = m.extent;
                float y0 = sampleTerrainHeight(x, z0, terrain) + 0.03f;
                float y1 = sampleTerrainHeight(x, z1, terrain) + 0.03f;
                ofDrawLine(x, y0, z0, x, y1, z1);
            }
            for (int iz = 0; iz <= n; ++iz) {
                float z = -m.extent + step * float(iz);
                float x0 = -m.extent;
                float x1 = m.extent;
                float y0 = sampleTerrainHeight(x0, z, terrain) + 0.03f;
                float y1 = sampleTerrainHeight(x1, z, terrain) + 0.03f;
                ofDrawLine(x0, y0, z, x1, y1, z);
            }
        }

        for (const auto& c : cells) {
            glm::vec3 p = mineCellWorldCenter(c.ix, c.iz, m, terrain);
            glm::vec3 n = sampleTerrainNormal(p.x, p.z, terrain);
            glm::vec3 up = n;
            glm::vec3 right = glm::normalize(glm::cross(glm::vec3(0.f, 1.f, 0.f), up));
            if (glm::length(right) < 1e-5f)
                right = {1.f, 0.f, 0.f};

            if (!c.isMine && !c.hasFlag) {
                ofSetColor(70, 82, 100, wireframe ? 140 : 90);
                ofDrawBox(p + up * 0.08f, step * 0.42f, 0.06f, step * 0.42f);
            }

            if (m.showAdjacentNums && !c.isMine && c.adjMines > 0 && !c.hasFlag) {
                ofSetColor(200, 210, 230);
                ofDrawBitmapString(ofToString(c.adjMines), p.x - 4.f, p.y + 12.f);
            }

            if (m.showFlags && c.hasFlag) {
                const float poleH = step * 0.55f;
                const float flagW = step * 0.32f;
                glm::vec3 base = p + up * 0.1f;
                ofSetColor(220, 220, 230);
                ofDrawLine(base, base + up * poleH);
                ofSetColor(220, 50, 45);
                glm::vec3 tip = base + up * poleH;
                ofDrawLine(tip, tip + right * flagW);
                ofDrawLine(tip, tip + right * flagW * 0.55f - up * flagW * 0.45f);
                ofDrawLine(tip, tip - up * flagW * 0.45f);
            }

            // Mines stay hidden until you drive over them (Minesweeper rules).
        }

        ofSetLineWidth(1.f);
        ofPopStyle();
    }
};
