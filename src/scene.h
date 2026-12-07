#pragma once
#include <cstdint>

#include "physics.h"

// Параметры демонстрационной сцены (все числа в пикселях и секундах).
namespace cfg {
constexpr float kArenaW = 1280.f;
constexpr float kArenaH = 720.f;

// Тонкая стенка для демонстрации туннелирования.
constexpr float kThinWallX = 900.f;
constexpr float kThinWallThickness = 10.f;

// Начальные параметры снаряда.
constexpr float kProjectileRadius = 4.f;
constexpr float kProjectileSpeed = 2000.f;
constexpr float kProjectileX = 120.f;
constexpr float kProjectileY = 400.f;

constexpr int kStaticCount = 5;  // неподвижные препятствия (3..10 по заданию)
constexpr float kStaticRadius = 24.f;  // x2 от радиуса обычных тел (по заданию)
constexpr int kNormalCount = 30;       // обычные тела (10..100 по заданию)
constexpr float kNormalRadius = 12.f;

constexpr uint32_t kSceneSeed = 42u;  // фиксированный seed => детерминизм
}  // namespace cfg

// Собирает арену: борта, тонкая стенка, статичные препятствия,
// kNormalCount обычных шаров от фиксированного seed (без снарядов).
World buildScene(uint32_t seed = cfg::kSceneSeed);

// Выпускает снаряд в тонкую стенку (группа Fast240).
void fireProjectile(World& w, float speed = cfg::kProjectileSpeed);

// Число живых снарядов (для ограничения 1..10 по заданию).
int countProjectiles(const World& w);
