#pragma once
#include "physics.h"
#include <cstdint>

// Параметры демонстрационной сцены (все числа в пикселях и секундах).
namespace cfg {
    constexpr float kArenaW = 1280.f;
    constexpr float kArenaH = 720.f;

    // Тонкая стенка для демонстрации туннелирования.
    constexpr float kThinWallX         = 900.f;
    constexpr float kThinWallThickness = 10.f;

    // Снаряд: 2000 px/с при шаге 1/60 с проходит 33,3 px за шаг —
    // больше, чем окно контакта (10 + 2·4 = 18 px), поэтому дискретная
    // проверка его "не видит", а CCD и подшаги 240 Гц — видят.
    constexpr float kProjectileRadius = 4.f;
    constexpr float kProjectileSpeed  = 2000.f;
    constexpr float kProjectileX      = 120.f;
    constexpr float kProjectileY      = 400.f;

    constexpr int   kStaticCount  = 5;   // неподвижные препятствия (3..10 по заданию)
    constexpr float kStaticRadius = 24.f; // x2 от радиуса обычных тел (по заданию)
    constexpr int   kNormalCount  = 30;   // обычные тела (10..100 по заданию)
    constexpr float kNormalRadius = 12.f;

    constexpr uint32_t kSceneSeed = 42u; // фиксированный seed => детерминизм
}

// Собирает арену: борта, тонкая стенка, статичные препятствия,
// kNormalCount обычных шаров от фиксированного seed (без снарядов).
World buildScene(uint32_t seed = cfg::kSceneSeed);

// Выпускает снаряд в тонкую стенку (группа Fast240).
void fireProjectile(World& w, float speed = cfg::kProjectileSpeed);

// Число живых снарядов (для ограничения 1..10 по заданию).
int countProjectiles(const World& w);
