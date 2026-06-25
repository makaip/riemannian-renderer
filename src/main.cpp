#define SDL_MAIN_HANDLED
#include <SDL2/SDL.h>
#include <stdio.h>

#include <vector>

// clang-format off
uint32_t packRGBAasARGB(uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    return (static_cast<uint32_t>(a) << 24) | 
           (static_cast<uint32_t>(r) << 16) | 
           (static_cast<uint32_t>(g) << 8)  | 
           (static_cast<uint32_t>(b));
}
// clang-format on

int main() {
    const int WIDTH = 640;
    const int HEIGHT = 400;

    SDL_Window* window = SDL_CreateWindow("pixels", 100, 100, WIDTH, HEIGHT, 0);
    SDL_Renderer* renderer =
        SDL_CreateRenderer(window, -1, SDL_RENDERER_SOFTWARE);
    SDL_Texture* texture =
        SDL_CreateTexture(renderer, SDL_PIXELFORMAT_ARGB8888,
                          SDL_TEXTUREACCESS_STREAMING, WIDTH, HEIGHT);

    std::vector<uint32_t> pixels(WIDTH * HEIGHT);

    uint8_t r = 255, g = 99, b = 71, a = 255;
    uint32_t hexValue = packRGBAasARGB(r, g, b, a);

    bool running = true;
    while (running) {
        SDL_Event e;

        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_QUIT) running = false;
        }

        for (int y = 0; y < HEIGHT; y++)
            for (int x = 0; x < WIDTH; x++) pixels[y * WIDTH + x] = hexValue;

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