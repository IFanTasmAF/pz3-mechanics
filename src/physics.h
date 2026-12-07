#pragma once
#include <vector>
#include "vec2.h"

// Режим обнаружения столкновений.
enum class CollisionMode {
    Discrete, // проверка пересечения только в конце шага (туннелирование возможно)
    CCD       // поиск момента столкновения внутри шага (swept collision)
};

// Группа частоты обновления для multi-rate симуляции.
enum class RateGroup : int {
    Static   = 0, // неподвижные препятствия
    Normal60 = 1, // обычные объекты, шаг 1/60 с
    Fast240  = 2  // быстрые объекты (снаряды), шаг 1/240 с
};

// Круглое твёрдое тело.
struct Body {
    Vec2  pos, vel;
    float radius  = 10.f;
    float invMass = 1.f; // 0 => тело статично
    RateGroup group = RateGroup::Normal60;
    bool isProjectile = false; // снаряд демо-стенки (для статистики и подсветки)
};

// Статичное препятствие — axis-aligned box (стена).
struct Wall {
    Vec2 mn, mx;
};

// Мир: набор тел и стен + параметры симуляции.
struct World {
    std::vector<Body> bodies;
    std::vector<Wall> walls;

    float gravity     = 980.f; // px/с^2
    float restitution = 0.8f;  // коэффициент восстановления (упругость удара)
    CollisionMode mode = CollisionMode::Discrete;

    // Один шаг для тел группы g. Тела других групп на время шага "заморожены"
    // (их позиции используются как есть) — это и есть суть multi-rate подхода.
    void stepGroup(RateGroup g, float dt);

    // Полный кадр 60 Гц: обычные тела — 1 шаг 1/60, быстрые — 4 подшага 1/240.
    // Возвращает число выполненных подшагов быстрой группы (для статистики).
    int stepFrame60Hz(bool multiRate);

private:
    void integrateForces(RateGroup g, float dt);
    void stepDiscrete(RateGroup g, float dt);
    void stepCCD(RateGroup g, float dt);

    void resolveOverlap(Body& a, Body& b);
    void resolveOverlapWall(Body& a, const Wall& w);
    void collideBodies(Body& a, Body& b);
    void collideWithWall(Body& a, const Vec2& normal);
};

// --- Геометрия CCD (объявлены отдельно для юнит-тестов) ---

// Момент первого касания круга, летящего из p со скоростью v,
// со статичным кругом с центром q. R — сумма радиусов.
// Возвращает true и время tHit в [0, tMax], если касание есть.
bool sweptCircleVsCircle(Vec2 p, Vec2 v, Vec2 q, float R, float tMax, float& tHit);

// Момент входа центра круга радиуса r, летящего из p со скоростью v,
// в стену-AABB, расширенную на r (сумма Минковского).
// Возвращает true, время tHit и нормаль грани в точке входа.
bool sweptCircleVsAABB(Vec2 p, Vec2 v, float r, const Wall& w, float tMax,
                       float& tHit, Vec2& normal);
