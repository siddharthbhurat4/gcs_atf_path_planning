#include <vector>
#include <algorithm>
#include <cmath>

struct Costmap
{
    int width {0};
    int height {0};
    double resolution {0.05};
    std::vector<int8_t> map_data;  // ✓ Changed to int8_t
    
    // Grid coordinate bounds check
    bool inBounds(int x, int y) const {
        return x >= 0 && y >= 0 && x < width && y < height;
    }
    
    int8_t at(int x, int y) const {
        if (!inBounds(x, y)) return -1;
        return map_data[x + (y * width)];
    }
    
    bool traversable(int x, int y) const {
        if (!inBounds(x, y)) return false;
        int8_t val = map_data[x + (y * width)];
        return val == 0;  // Traversable if not occupied
    }
    
    void inflate(int radius_cells) {
        auto original = map_data;
        for(int y = 0; y < height; ++y) {
            for(int x = 0; x < width; ++x) {
                if (original[x + (y * width)] > 90) {  // ✓ Fixed for int8_t
                    for(int dy = -radius_cells; dy <= radius_cells; ++dy) {  // ✓ Fixed <=
                        for(int dx = -radius_cells; dx <= radius_cells; ++dx) {  // ✓ Fixed <=
                            int nx = x + dx, ny = y + dy;
                            if(!inBounds(nx, ny)) continue;
                            
                            float dist = std::hypot(dx, dy);
                            if (dist > radius_cells) continue;
                            
                            int8_t costmap_val = static_cast<int8_t>(100 * std::exp(-dist / radius_cells));
                            map_data[nx + (width * ny)] = std::max(costmap_val, map_data[nx + (width * ny)]);
                        }
                    }
                }
            }
        }
    }
};