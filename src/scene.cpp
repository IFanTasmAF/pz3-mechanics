#include "scene.h"

namespace {

// Линейный конгруэнтный генератор — детерминированный, без <random>.
struct Lcg {
    uint32_t s;
    explicit Lcg(uint32_t seed) : s(seed) {}
    uint32_t next() { s = s * 1664525u + 1013904223u; return s; }
    float uniform(float lo, float hi) {
        return lo + (hi - lo) * (float(next() >> 8) / float(1u << 24));
    }
};

} // namespace

World buildScene(uint32_t seed)
{
    World w;
    w.gravity = 980.f;
    w.restitution = 0.8f;

    const float T = 20.f; // толщина бортов арены (за пределами экрана)

    // Борта арены: пол, потолок, левая и правая стены.
    w.walls.push_back({{-T, cfg::kArenaH}, {cfg::kArenaW + T, cfg::kArenaH + T}}); // пол
    w.walls.push_back({{-T, -T},             {cfg::kArenaW + T, 0.f}});            // потолок
    w.walls.push_back({{-T, 0.f},            {0.f, cfg::kArenaH}});                // левая
    w.walls.push_back({{cfg::kArenaW, 0.f},  {cfg::kArenaW + T, cfg::kArenaH}});   // правая

    // Тонкая стенка — мишень для снаряда.
    w.walls.push_back({{cfg::kThinWallX, 150.f},
                       {cfg::kThinWallX + cfg::kThinWallThickness, 650.f}});

    // Неподвижные препятствия (удвоенный размер).
    const Vec2 staticPos[cfg::kStaticCount] = {
        {250.f, 600.f}, {450.f, 650.f}, {650.f, 610.f}, {1100.f, 620.f}, {1180.f, 480.f}
    };
    for (int i = 0; i < cfg::kStaticCount; ++i) {
        Body b;
        b.pos = staticPos[i];
        b.radius = cfg::kStaticRadius;
        b.invMass = 0.f;
        b.group = RateGroup::Static;
        w.bodies.push_back(b);
    }

    // Обычные шары в верхней части арены, детерминированно от seed.
    Lcg rng(seed);
    for (int i = 0; i < cfg::kNormalCount; ++i) {
        Body b;
        b.pos = {rng.uniform(60.f, 820.f), rng.uniform(60.f, 300.f)};
        b.vel = {rng.uniform(-60.f, 60.f), 0.f};
        b.radius = cfg::kNormalRadius;
        b.invMass = 1.f;
        b.group = RateGroup::Normal60;
        w.bodies.push_back(b);
    }
    return w;
}

void fireProjectile(World& w, float speed)
{
    Body b;
    b.pos = {cfg::kProjectileX, cfg::kProjectileY};
    b.vel = {speed, 0.f};
    b.radius = cfg::kProjectileRadius;
    b.invMass = 1.f;
    b.group = RateGroup::Fast240;
    b.isProjectile = true;
    w.bodies.push_back(b);
}

int countProjectiles(const World& w)
{
    int n = 0;
    for (const auto& b : w.bodies)
        if (b.isProjectile) ++n;
    return n;
}
