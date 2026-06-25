#define SDL_MAIN_HANDLED
#include <SDL2/SDL.h>
#include <stdio.h>

#include <vector>
#include <iostream>
#include <memory>
#include <random>
#include <chrono>


#include "vecs.h"
#include "mats.h"
#include "camera.h"
#include "shapes.h"
#include "world.h"

int main() {
    const int WIDTH = 400;
    const int HEIGHT = 400;

    SDL_Window* window = SDL_CreateWindow("pixels", 100, 100, WIDTH, HEIGHT, 0);
    SDL_Renderer* renderer =
        SDL_CreateRenderer(window, -1, SDL_RENDERER_SOFTWARE);
    SDL_Texture* texture =
        SDL_CreateTexture(renderer, SDL_PIXELFORMAT_ARGB8888,
                          SDL_TEXTUREACCESS_STREAMING, WIDTH, HEIGHT);
    
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_real_distribution<double> dist(-10.0, 10.0);
    
    Camera camera{};
    Manifold manifold{};
    std::vector<std::unique_ptr<Shape>> scene;
    
    // auto plane = std::make_unique<Plane>();
    // plane->normal = vec3{0, 1, 0};
    // plane->height = 0;
    // scene.push_back(std::move(plane));

    for (int i = 0; i < 300; i++) {
        auto sphere = std::make_unique<Sphere>();
        sphere->position = vec3{dist(gen), dist(gen), dist(gen)};
        sphere->radius = 0.25;
        scene.push_back(std::move(sphere));
    }

    camera.position = vec3{0.1, 0.1, 0.1};
    camera.rotation = vec3{0, 0, 0.5};

    camera.image_width = WIDTH;
    camera.image_height = HEIGHT;

    std::vector<uint32_t> pixels(WIDTH * HEIGHT);
    
    auto start = std::chrono::steady_clock::now();
    camera.render(manifold, scene, pixels);
    auto end = std::chrono::steady_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
    std::cout << "Elapsed time: " << duration.count() << " microseconds\n";

    
    bool running = true;
    while (running) {
        SDL_Event e;

        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_QUIT) running = false;
        }

        SDL_UpdateTexture(texture, NULL, pixels.data(),
                          WIDTH * sizeof(uint32_t));
        SDL_RenderCopy(renderer, texture, NULL, NULL);
        SDL_RenderPresent(renderer);
    }

    SDL_DestroyTexture(texture);
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();

    return 0;
}