#include "physics.h"
#include <algorithm>
#include <cmath>

namespace {
constexpr float kEps = 1e-9f;
constexpr int   kMaxCCDIters = 8; // ограничение на число столкновений внутри одного шага
}

// ==================== геометрия CCD ====================

bool sweptCircleVsCircle(Vec2 p, Vec2 v, Vec2 q, float R, float tMax, float& tHit)
{
    // |p + v t - q|^2 = R^2  ->  a t^2 + b t + c = 0
    Vec2 d = p - q;
    float a = v.dot(v);
    if (a < kEps) return false;          // нет относительного движения
    float b = 2.f * d.dot(v);
    float c = d.dot(d) - R * R;
    if (c <= 0.f) {
        // Уже пересекаются: столкновение "сейчас", только если сближаются.
        if (b < 0.f) { tHit = 0.f; return true; }
        return false;
    }
    if (b >= 0.f) return false;          // расстаются
    float disc = b * b - 4.f * a * c;
    if (disc < 0.f) return false;        // траектории не пересекаются
    float t = (-b - std::sqrt(disc)) / (2.f * a);
    if (t < 0.f || t > tMax) return false;
    tHit = t;
    return true;
}

bool sweptCircleVsAABB(Vec2 p, Vec2 v, float r, const Wall& w, float tMax,
                       float& tHit, Vec2& normal)
{
    // Стена расширяется на радиус круга, круг сводится к точке (ray vs slab).
    float mnX = w.mn.x - r, mxX = w.mx.x + r;
    float mnY = w.mn.y - r, mxY = w.mx.y + r;

    float tEnter = -1e30f, tExit = 1e30f;
    Vec2 nEnter{0.f, 0.f};

    auto slab = [&](float pC, float vC, float mn, float mx, Vec2 nAxis) -> bool {
        if (std::fabs(vC) < kEps) {
            // Параллельно граням: должны быть внутри полосы, иначе попадания нет.
            return pC >= mn && pC <= mx;
        }
        float t1 = (mn - pC) / vC;
        float t2 = (mx - pC) / vC;
        Vec2 n = nAxis;
        if (t1 > t2) { std::swap(t1, t2); n = nAxis * -1.f; }
        if (t1 > tEnter) { tEnter = t1; nEnter = n; }
        tExit = std::min(tExit, t2);
        return tEnter <= tExit;
    };

    if (!slab(p.x, v.x, mnX, mxX, {-1.f, 0.f})) return false;
    if (!slab(p.y, v.y, mnY, mxY, {0.f, -1.f})) return false;
    if (tExit <= 0.f) return false;      // стена позади или точка уходит с её границы

    float t = std::max(tEnter, 0.f);
    if (t > tMax) return false;
    tHit = t;
    // Если центр стартовал внутри расширенного бокса, выталкиваем к ближайшей грани.
    if (tEnter < 0.f) {
        float dxMin = p.x - mnX, dxMax = mxX - p.x;
        float dyMin = p.y - mnY, dyMax = mxY - p.y;
        float m = std::min({dxMin, dxMax, dyMin, dyMax});
        if      (m == dxMin) normal = {-1.f, 0.f};
        else if (m == dxMax) normal = { 1.f, 0.f};
        else if (m == dyMin) normal = { 0.f,-1.f};
        else                 normal = { 0.f, 1.f};
    } else {
        normal = nEnter;
    }
    return true;
}

// ==================== World ====================

void World::integrateForces(RateGroup g, float dt)
{
    for (auto& b : bodies) {
        if (b.group != g || b.invMass == 0.f) continue;
        b.vel.y += gravity * dt; // полуявный Эйлер: сначала скорость, затем позиция
    }
}

int World::stepFrame60Hz(bool multiRate)
{
    constexpr float dt60  = 1.f / 60.f;
    constexpr float dt240 = 1.f / 240.f;

    stepGroup(RateGroup::Normal60, dt60);

    int substeps = 1;
    if (multiRate) {
        // Быстрые тела делают 4 подшага на каждый шаг обычных.
        substeps = 4;
        for (int i = 0; i < 4; ++i)
            stepGroup(RateGroup::Fast240, dt240);
    } else {
        stepGroup(RateGroup::Fast240, dt60);
    }
    return substeps;
}

void World::stepGroup(RateGroup g, float dt)
{
    if (mode == CollisionMode::CCD) stepCCD(g, dt);
    else                            stepDiscrete(g, dt);
}

// ---------- дискретная проверка (туннелирует при больших скоростях) ----------

void World::stepDiscrete(RateGroup g, float dt)
{
    integrateForces(g, dt);
    for (auto& b : bodies)
        if (b.group == g && b.invMass != 0.f)
            b.pos += b.vel * dt;

    // Несколько итераций разрешения, чтобы стеки и цепочки контактов успокаивались.
    for (int iter = 0; iter < 2; ++iter) {
        for (size_t i = 0; i < bodies.size(); ++i) {
            Body& a = bodies[i];
            if (a.group != g || a.invMass == 0.f) continue;

            for (size_t j = 0; j < bodies.size(); ++j) {
                if (i == j) continue;
                // с парой из своей группы разбираемся один раз (i < j)
                if (bodies[j].group == g && j < i) continue;
                resolveOverlap(a, bodies[j]);
            }
            for (const Wall& w : walls)
                resolveOverlapWall(a, w);
        }
    }
}

void World::resolveOverlap(Body& a, Body& b)
{
    Vec2 d = b.pos - a.pos;
    float dist = d.length();
    float R = a.radius + b.radius;
    if (dist >= R) return;

    Vec2 n = dist > kEps ? d * (1.f / dist) : Vec2{1.f, 0.f};
    float pen = R - dist;

    // Позиционная коррекция пропорционально обратным массам.
    float invSum = a.invMass + b.invMass;
    if (invSum > kEps) {
        float corrA = pen * (a.invMass / invSum);
        float corrB = pen * (b.invMass / invSum);
        a.pos += n * -corrA;
        if (b.invMass != 0.f) b.pos += n * corrB;
    }

    // Импульс только если тела сближаются.
    float relVel = (b.vel - a.vel).dot(n);
    if (relVel < 0.f && invSum > kEps) {
        float j = -(1.f + restitution) * relVel / invSum;
        a.vel += n * (-j * a.invMass);
        if (b.invMass != 0.f) b.vel += n * (j * b.invMass);
    }
}

void World::resolveOverlapWall(Body& a, const Wall& w)
{
    // Ближайшая точка стены к центру круга.
    float cx = std::clamp(a.pos.x, w.mn.x, w.mx.x);
    float cy = std::clamp(a.pos.y, w.mn.y, w.mx.y);
    Vec2 d = a.pos - Vec2{cx, cy};
    float dist = d.length();

    Vec2 n;
    float pen;
    if (dist > kEps) {
        if (dist >= a.radius) return;
        n = d * (1.f / dist);
        pen = a.radius - dist;
    } else {
        // Центр внутри стены: выталкиваем к ближайшей грани.
        float dxMin = a.pos.x - w.mn.x, dxMax = w.mx.x - a.pos.x;
        float dyMin = a.pos.y - w.mn.y, dyMax = w.mx.y - a.pos.y;
        float m = std::min({dxMin, dxMax, dyMin, dyMax});
        if      (m == dxMin) { n = {-1.f, 0.f}; pen = dxMin + a.radius; }
        else if (m == dxMax) { n = { 1.f, 0.f}; pen = dxMax + a.radius; }
        else if (m == dyMin) { n = { 0.f,-1.f}; pen = dyMin + a.radius; }
        else                 { n = { 0.f, 1.f}; pen = dyMax + a.radius; }
    }

    a.pos += n * pen;
    float vn = a.vel.dot(n);
    if (vn < 0.f)
        a.vel = a.vel - n * ((1.f + restitution) * vn);
}

// ---------- CCD: непрерывное обнаружение столкновений ----------

void World::stepCCD(RateGroup g, float dt)
{
    float remaining = dt;

    for (int iter = 0; iter < kMaxCCDIters && remaining > kEps; ++iter) {
        // Ищем самое раннее столкновение внутри оставшегося времени.
        float bestT = remaining;
        int   hitI = -1, hitJ = -1;   // hitJ == -2 => столкновение со стеной hitWall
        int   hitWall = -1;
        Vec2  wallN{0.f, 0.f};

        for (size_t i = 0; i < bodies.size(); ++i) {
            const Body& a = bodies[i];
            if (a.group != g || a.invMass == 0.f) continue;

            for (size_t j = 0; j < bodies.size(); ++j) {
                if (i == j) continue;
                if (bodies[j].group == g && j < i) continue;
                const Body& b = bodies[j];

                // Относительная скорость: тела своей группы движутся, чужие — заморожены.
                Vec2 vrel = (b.group == g && b.invMass != 0.f) ? (a.vel - b.vel) : a.vel;
                float t;
                if (sweptCircleVsCircle(a.pos, vrel, b.pos, a.radius + b.radius, bestT, t)) {
                    if (hitI < 0 || t < bestT) { bestT = t; hitI = (int)i; hitJ = (int)j; hitWall = -1; }
                }
            }
            for (size_t k = 0; k < walls.size(); ++k) {
                float t; Vec2 n;
                if (sweptCircleVsAABB(a.pos, a.vel, a.radius, walls[k], bestT, t, n)) {
                    if (hitI < 0 || t < bestT) { bestT = t; hitI = (int)i; hitJ = -2; hitWall = (int)k; wallN = n; }
                }
            }
        }

        // Гравитация и движение до момента столкновения.
        integrateForces(g, bestT);
        for (auto& b : bodies)
            if (b.group == g && b.invMass != 0.f)
                b.pos += b.vel * bestT;
        remaining -= bestT;

        if (hitI < 0) break; // столкновений больше нет

        if (hitJ >= 0) {
            collideBodies(bodies[hitI], bodies[hitJ]);
        } else {
            collideWithWall(bodies[hitI], wallN);
        }
    }
}

void World::collideBodies(Body& a, Body& b)
{
    Vec2 n = (b.pos - a.pos).normalized();
    if (n.lengthSq() < kEps) n = {1.f, 0.f};

    float invSum = a.invMass + b.invMass;
    if (invSum < kEps) return;

    float relVel = (b.vel - a.vel).dot(n);
    if (relVel >= 0.f) return; // уже расстаются
    float j = -(1.f + restitution) * relVel / invSum;
    a.vel += n * (-j * a.invMass);
    if (b.invMass != 0.f) b.vel += n * (j * b.invMass);

    // Небольшая позиционная коррекция против "залипания" при следующих итерациях.
    Vec2 d = b.pos - a.pos;
    float pen = (a.radius + b.radius) - d.length();
    if (pen > 0.f) {
        a.pos += n * (-0.5f * pen * (a.invMass / invSum));
        if (b.invMass != 0.f) b.pos += n * (0.5f * pen * (b.invMass / invSum));
    }
}

void World::collideWithWall(Body& a, const Vec2& normal)
{
    float vn = a.vel.dot(normal);
    if (vn < 0.f)
        a.vel = a.vel - normal * ((1.f + restitution) * vn);
}
