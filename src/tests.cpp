#include "scene.h"
#include <chrono>
#include <cmath>
#include <cstdio>

// Консольные проверки физики без окна: pz3_mechanics.exe --test
// Каждый тест печатает PASS/FAIL и ключевые числа — они же идут в отчёт.

namespace {

int g_failures = 0;

void check(bool ok, const char* name, const char* detail)
{
    std::printf("[%s] %s: %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (!ok) ++g_failures;
}

// Минимальный мир: без гравитации, только тонкая стенка и один снаряд.
World projectileWorld()
{
    World w;
    w.gravity = 0.f;
    w.restitution = 0.8f;
    w.walls.push_back({{cfg::kThinWallX, 0.f},
                       {cfg::kThinWallX + cfg::kThinWallThickness, cfg::kArenaH}});
    fireProjectile(w);
    return w;
}

const Body& projectile(const World& w)
{
    for (const auto& b : w.bodies)
        if (b.isProjectile) return b;
    return w.bodies.front();
}

// --- 1. Геометрия CCD: круг-круг ---
void testSweptCircleCircle()
{
    float t;
    bool hit = sweptCircleVsCircle({0.f, 0.f}, {10.f, 0.f}, {100.f, 0.f}, 10.f, 20.f, t);
    // (100 - 10) / 10 = 9 с
    check(hit && std::fabs(t - 9.f) < 1e-4f, "sweptCircleVsCircle",
          hit ? "t = 9.000 c (аналитика)" : "не найдено столкновение");
}

// --- 2. Геометрия CCD: круг-стена ---
void testSweptCircleWall()
{
    Wall wall{{900.f, 0.f}, {910.f, 720.f}};
    float t; Vec2 n;
    bool hit = sweptCircleVsAABB({120.f, 400.f}, {2000.f, 0.f}, 4.f, wall, 1.f, t, n);
    // контакт при pos.x = 900 - 4 => t = (896 - 120) / 2000 = 0.388 с
    check(hit && std::fabs(t - 0.388f) < 1e-3f && n.x < 0.f, "sweptCircleVsAABB",
          "t = 0.388 c, нормаль (-1, 0)");
}

// --- 3. Дискретный режим: снаряд туннелирует ---
void testDiscreteTunnels()
{
    World w = projectileWorld();
    w.mode = CollisionMode::Discrete;
    for (int i = 0; i < 60; ++i) w.stepGroup(RateGroup::Fast240, 1.f / 60.f);

    const Body& p = projectile(w);
    char buf[128];
    std::snprintf(buf, sizeof buf, "x = %.1f px (> 914), vx = %.0f px/с — стенка пройдена",
                  p.pos.x, p.vel.x);
    check(p.pos.x > 914.f && p.vel.x > 0.f, "Discrete 60 Гц туннелирует", buf);
}

// --- 4. CCD: тот же снаряд отскакивает ---
void testCCDBlocks()
{
    World w = projectileWorld();
    w.mode = CollisionMode::CCD;
    for (int i = 0; i < 60; ++i) w.stepGroup(RateGroup::Fast240, 1.f / 60.f);

    const Body& p = projectile(w);
    char buf[128];
    std::snprintf(buf, sizeof buf, "x = %.1f px (< 896), vx = %.0f px/с — отскок",
                  p.pos.x, p.vel.x);
    check(p.pos.x < 896.f && p.vel.x < 0.f, "CCD 60 Гц блокирует", buf);
}

// --- 5. Multi-rate 240 Гц: тот же снаряд отскакивает без CCD ---
void testMultiRateBlocks()
{
    World w = projectileWorld();
    w.mode = CollisionMode::Discrete;
    for (int i = 0; i < 60; ++i) w.stepFrame60Hz(true);

    const Body& p = projectile(w);
    char buf[128];
    std::snprintf(buf, sizeof buf, "x = %.1f px (< 896), vx = %.0f px/с — отскок на 240 Гц",
                  p.pos.x, p.vel.x);
    check(p.pos.x < 896.f && p.vel.x < 0.f, "Multi-rate 240 Гц блокирует", buf);
}

// --- 5b. Предел multi-rate: при 6000 px/с снаряд туннелирует и на 240 Гц ---
void testMultiRateLimit()
{
    // Окно контакта 18 px; на 240 Гц шаг 6000/240 = 25 px > 18 px — туннелирование.
    World w = projectileWorld();
    w.mode = CollisionMode::Discrete;
    for (auto& b : w.bodies)
        if (b.isProjectile) b.vel = {6000.f, 0.f};
    for (int i = 0; i < 60; ++i) w.stepFrame60Hz(true);

    const Body& p = projectile(w);
    char buf[128];
    std::snprintf(buf, sizeof buf, "6000 px/с: x = %.1f px (> 914), vx = %.0f — предел multi-rate",
                  p.pos.x, p.vel.x);
    check(p.pos.x > 914.f && p.vel.x > 0.f, "Multi-rate предел (6000 px/с)", buf);
}

void testCircleResponse(CollisionMode mode, float dt, bool approaching, const char* name)
{
    World w;
    w.mode = mode;
    w.gravity = 0.f;
    w.restitution = 1.f;

    Body a, b;
    a.pos = {0.f, 0.f};
    b.pos = {approaching ? 4.f : 1.5f, 0.f};
    a.radius = b.radius = 1.f;
    a.invMass = b.invMass = 1.f;
    a.vel = {approaching ? 2.f : -2.f, 0.f};
    b.vel = {-a.vel.x, 0.f};
    w.bodies = {a, b};

    w.stepGroup(RateGroup::Normal60, dt);
    check(std::fabs(w.bodies[0].vel.x + 2.f) < 1e-5f &&
          std::fabs(w.bodies[1].vel.x - 2.f) < 1e-5f,
          name, "после шага vx = -2, +2 px/с");
}

void testCCDWallAtStepEnd()
{
    World w;
    w.mode = CollisionMode::CCD;
    w.gravity = 0.f;
    w.restitution = 1.f;
    w.walls.push_back({{3.f, -5.f}, {4.f, 5.f}});
    Body b;
    b.radius = b.invMass = 1.f;
    b.vel = {4.f, 0.f};
    w.bodies.push_back(b);

    w.stepGroup(RateGroup::Normal60, 0.5f);
    check(w.bodies[0].pos.x == 2.f && w.bodies[0].vel.x == -4.f,
          "CCD: стена на границе шага", "касание при t = 0,5 с и отскок в том же шаге");
}

// --- 6. Детерминизм: два прогона сцены дают битово одинаковый результат ---
void testDeterminism()
{
    auto run = [] {
        World w = buildScene();
        fireProjectile(w);
        w.mode = CollisionMode::Discrete;
        for (int i = 0; i < 300; ++i) w.stepFrame60Hz(true);
        return w;
    };
    World a = run(), b = run();

    bool same = a.bodies.size() == b.bodies.size();
    for (size_t i = 0; same && i < a.bodies.size(); ++i)
        same = a.bodies[i].pos.x == b.bodies[i].pos.x
            && a.bodies[i].pos.y == b.bodies[i].pos.y
            && a.bodies[i].vel.x == b.bodies[i].vel.x
            && a.bodies[i].vel.y == b.bodies[i].vel.y;

    check(same, "Детерминизм (2 прогона x 300 кадров)",
          same ? "позиции и скорости всех тел совпали при сравнении оператором ==" : "результаты разошлись");
}

// --- 7. Тайминги: среднее время шага физики на кадр ---
void testTiming()
{
    struct Case { const char* name; CollisionMode mode; bool multiRate; };
    const Case cases[3] = {
        {"Discrete 60 Гц (все тела)", CollisionMode::Discrete, false},
        {"CCD 60 Гц (все тела)",      CollisionMode::CCD,      false},
        {"Multi-rate 60/240 Гц",      CollisionMode::Discrete, true },
    };

    std::printf("\n--- Время шага физики (сцена: %d шаров + снаряд, 600 кадров) ---\n",
                cfg::kNormalCount);
    for (const auto& c : cases) {
        World w = buildScene();
        fireProjectile(w);
        w.mode = c.mode;

        // прогрев
        for (int i = 0; i < 60; ++i) w.stepFrame60Hz(c.multiRate);

        auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < 600; ++i) w.stepFrame60Hz(c.multiRate);
        auto t1 = std::chrono::steady_clock::now();

        double ms = std::chrono::duration<double, std::milli>(t1 - t0).count() / 600.0;
        std::printf("  %-28s %8.4f ms/кадр\n", c.name, ms);
    }
    std::printf("(бюджет кадра 60 FPS — 16.67 ms; замеры на конкретной машине, без рендера)\n");
}

} // namespace

int runTests()
{
    std::printf("=== PZ3 mechanics: headless tests ===\n\n");
    testSweptCircleCircle();
    testSweptCircleWall();
    testDiscreteTunnels();
    testCCDBlocks();
    testMultiRateBlocks();
    testMultiRateLimit();
    testCircleResponse(CollisionMode::Discrete, 0.75f, true, "Discrete: обмен скоростями кругов");
    testCircleResponse(CollisionMode::Discrete, 0.0625f, false, "Discrete: круги расходятся");
    testCircleResponse(CollisionMode::CCD, 0.75f, true, "CCD: обмен скоростями кругов");
    testCircleResponse(CollisionMode::CCD, 0.5f, true, "CCD: круги на границе шага");
    testCCDWallAtStepEnd();
    testDeterminism();
    testTiming();

    std::printf("\n%s (не пройдено: %d)\n",
                g_failures == 0 ? "ALL TESTS PASSED" : "THERE ARE FAILURES", g_failures);
    return g_failures == 0 ? 0 : 1;
}
