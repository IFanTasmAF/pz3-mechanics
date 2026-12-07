#include <SFML/Graphics.hpp>
#include "scene.h"
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

int runTests(); // tests.cpp

// Режим работы приложения (переключается клавишами 1/2/3).
enum class AppMode { Discrete, CCD, MultiRate };

const char* modeName(AppMode m)
{
    switch (m) {
    case AppMode::Discrete:  return "DISCRETE 60 Hz";
    case AppMode::CCD:       return "CCD 60 Hz";
    case AppMode::MultiRate: return "MULTI-RATE 60/240 Hz";
    }
    return "?";
}

// Кадр физики с базовым шагом baseDt (1/60 или 1/120) и быстрыми подшагами.
int stepFrame(World& w, bool multiRate, float baseDt)
{
    w.stepGroup(RateGroup::Normal60, baseDt);
    if (multiRate) {
        for (int i = 0; i < 4; ++i) w.stepGroup(RateGroup::Fast240, baseDt / 4.f);
        return 4;
    }
    w.stepGroup(RateGroup::Fast240, baseDt);
    return 1;
}

struct App {
    World world = buildScene();
    AppMode mode = AppMode::Discrete;
    float baseRate = 60.f;                    // 60 или 120 Гц (клавиша F)
    float projectileSpeed = cfg::kProjectileSpeed;
    bool paused = false;
    bool recording = false;
    int  recordedFrames = 0;
    int  frameCounter = 0;
    double physicsMsAvg = 0.0;
    int substeps = 1;

    void applyMode()
    {
        world.mode = (mode == AppMode::CCD) ? CollisionMode::CCD
                                            : CollisionMode::Discrete;
    }
    void reset()
    {
        world = buildScene();
        applyMode();
    }
    void fire()
    {
        if (countProjectiles(world) < 10)
            fireProjectile(world, projectileSpeed);
    }
};

void drawWorld(sf::RenderWindow& window, const World& world)
{
    // Стены; тонкая стенка выделена жёлтым.
    for (size_t i = 0; i < world.walls.size(); ++i) {
        const Wall& w = world.walls[i];
        sf::RectangleShape rect({w.mx.x - w.mn.x, w.mx.y - w.mn.y});
        rect.setPosition({w.mn.x, w.mn.y});
        bool thin = (w.mx.x - w.mn.x) <= cfg::kThinWallThickness + 0.5f
                 && (w.mx.y - w.mn.y) > 100.f;
        rect.setFillColor(thin ? sf::Color(230, 195, 60) : sf::Color(70, 74, 84));
        window.draw(rect);
    }
    // Тела.
    for (const Body& b : world.bodies) {
        sf::CircleShape c(b.radius);
        c.setOrigin({b.radius, b.radius});
        c.setPosition({b.pos.x, b.pos.y});
        if (b.isProjectile)              c.setFillColor(sf::Color(250, 110, 50));
        else if (b.invMass == 0.f)       c.setFillColor(sf::Color(125, 130, 140));
        else                             c.setFillColor(sf::Color(90, 170, 250));
        window.draw(c);
    }
}

void saveFrame(sf::RenderWindow& window, const std::string& dir, int index)
{
    sf::Texture tex(window.getSize());
    tex.update(window);
    sf::Image img = tex.copyToImage();
    char name[256];
    std::snprintf(name, sizeof name, "%s/frame_%04d.png", dir.c_str(), index);
    (void)img.saveToFile(name);
}

int runApp(bool demo)
{
    App app;
    app.applyMode();

    sf::RenderWindow window(sf::VideoMode({(unsigned)cfg::kArenaW, (unsigned)cfg::kArenaH}),
                            "PZ3 Mechanics: CCD vs multi-rate");
    window.setFramerateLimit(60);

    sf::Font font;
    if (!font.openFromFile("C:/Windows/Fonts/arial.ttf")) {
        std::printf("font not found\n");
        return 1;
    }

    std::filesystem::create_directories("frames");
    std::filesystem::create_directories("shots");

    // Сценарий демо-режима для записи GIF (18 с).
    struct DemoEvent { float t; AppMode mode; };
    const DemoEvent demoModes[3] = {
        {0.f,  AppMode::Discrete},
        {5.f,  AppMode::CCD},
        {10.f, AppMode::MultiRate},
    };
    const float demoFireTimes[] = {0.2f, 1.7f, 3.2f, 5.2f, 6.7f, 8.2f,
                                   10.2f, 11.7f, 13.2f, 14.7f};
    const float demoDuration = 18.f;
    int nextModeIdx = 0, nextFireIdx = 0;
    if (demo) app.recording = true;

    sf::Clock clock;
    float accumulator = 0.f;
    float elapsed = 0.f;

    while (window.isOpen()) {
        float frameDt = clock.restart().asSeconds();
        if (frameDt > 0.1f) frameDt = 0.1f; // защита от "спирали смерти"
        if (!app.paused) { accumulator += frameDt; elapsed += frameDt; }

        while (const std::optional<sf::Event> event = window.pollEvent()) {
            if (event->is<sf::Event::Closed>()) window.close();
            if (const auto* key = event->getIf<sf::Event::KeyPressed>()) {
                using Key = sf::Keyboard::Key;
                switch (key->code) {
                case Key::Escape: window.close(); break;
                case Key::Num1:   app.mode = AppMode::Discrete;  app.applyMode(); break;
                case Key::Num2:   app.mode = AppMode::CCD;       app.applyMode(); break;
                case Key::Num3:   app.mode = AppMode::MultiRate; app.applyMode(); break;
                case Key::R:      app.reset(); break;
                case Key::Space:  app.fire(); break;
                case Key::P:      app.paused = !app.paused; break;
                case Key::F:      app.baseRate = (app.baseRate == 60.f) ? 120.f : 60.f; break;
                case Key::Equal:  app.projectileSpeed = std::min(app.projectileSpeed + 200.f, 6000.f); break;
                case Key::Hyphen: app.projectileSpeed = std::max(app.projectileSpeed - 200.f, 200.f); break;
                case Key::LBracket: app.world.restitution = std::max(0.f, app.world.restitution - 0.1f); break;
                case Key::RBracket: app.world.restitution = std::min(1.f, app.world.restitution + 0.1f); break;
                case Key::G:      app.recording = !app.recording; break;
                case Key::F12:
                    saveFrame(window, "shots", app.frameCounter);
                    break;
                default: break;
                }
            }
        }

        // Фиксированный шаг физики с аккумулятором.
        const float baseDt = 1.f / app.baseRate;
        while (accumulator >= baseDt) {
            auto t0 = std::chrono::steady_clock::now();
            app.substeps = stepFrame(app.world, app.mode == AppMode::MultiRate, baseDt);
            auto t1 = std::chrono::steady_clock::now();
            double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
            app.physicsMsAvg = app.physicsMsAvg * 0.95 + ms * 0.05;
            accumulator -= baseDt;
        }

        // Сценарий демо-режима.
        if (demo) {
            if (nextModeIdx < 3 && elapsed >= demoModes[nextModeIdx].t) {
                app.mode = demoModes[nextModeIdx].mode;
                app.applyMode();
                std::printf("demo: t=%.1f mode=%s\n", elapsed, modeName(app.mode));
                ++nextModeIdx;
            }
            if (nextFireIdx < 10 && elapsed >= demoFireTimes[nextFireIdx]) {
                app.fire();
                ++nextFireIdx;
            }
            if (elapsed >= demoDuration) {
                std::printf("demo done, frames recorded: %d\n", app.recordedFrames);
                window.close();
            }
        }

        // --- рендер ---
        window.clear(sf::Color(22, 24, 30));
        drawWorld(window, app.world);

        // HUD.
        char hud[512];
        std::snprintf(hud, sizeof hud,
            "Mode [1/2/3]: %s   physics: %.3f ms/frame   substeps: %d\n"
            "Balls: %d normal + %d static, projectiles: %d   speed [+/-]: %.0f px/s\n"
            "restitution [ [/] ]: %.1f   base rate [F]: %.0f Hz   rec [G]: %s",
            modeName(app.mode), app.physicsMsAvg, app.substeps,
            cfg::kNormalCount, cfg::kStaticCount, countProjectiles(app.world),
            app.projectileSpeed, app.world.restitution, app.baseRate,
            app.recording ? "ON" : "off");
        sf::Text hudText(font, sf::String::fromUtf8(hud, hud + std::strlen(hud)), 15);
        hudText.setPosition({12.f, 8.f});
        hudText.setFillColor(sf::Color(220, 220, 225));
        window.draw(hudText);

        // Крупный баннер режима (для GIF).
        const char* banner = nullptr;
        if (app.mode == AppMode::Discrete)
            banner = "DISCRETE 60 Hz: 2000 px/s x 1/60 s = 33 px/step > wall 10 px => TUNNELING";
        else if (app.mode == AppMode::CCD)
            banner = "CCD: time-of-impact inside the step => projectile BOUNCES";
        else
            banner = "MULTI-RATE: projectile at 240 Hz (8 px/substep) => BOUNCES";
        sf::Text bannerText(font, banner, 20);
        bannerText.setPosition({12.f, 80.f});
        bannerText.setFillColor(sf::Color(255, 220, 90));
        window.draw(bannerText);

        window.display();

        if (app.recording && app.frameCounter % 2 == 0) {
            saveFrame(window, "frames", app.recordedFrames / 2);
        }
        if (app.recording) ++app.recordedFrames;
        ++app.frameCounter;
    }
    return 0;
}

int main(int argc, char** argv)
{
    if (argc > 1 && std::strcmp(argv[1], "--test") == 0)
        return runTests();
    bool demo = argc > 1 && std::strcmp(argv[1], "--demo") == 0;
    return runApp(demo);
}
