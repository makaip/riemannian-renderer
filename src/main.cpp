#define SDL_MAIN_HANDLED
#include <SDL2/SDL.h>
#include <stdio.h>

#include <vector>
#include <iostream>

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
    
    Camera camera{};
    Manifold manifold{};
    std::vector<Shape> scene;

    camera.image_width = WIDTH;
    camera.image_height = HEIGHT;

    std::vector<uint32_t> pixels(WIDTH * HEIGHT);

    camera.render(manifold, scene, pixels);
    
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