#include "../src/robot/src/data/vive_calibration.h"
#include <cassert>

int main() {
    const int raw[4][2] = {{6680,2334}, {5110,5131}, {1246,5214}, {1361,2827}};
    const int grid[4][2] = {{1000,8000}, {1000,1000}, {8000,1000}, {8000,8000}};
    for (int i=0; i<4; ++i) {
        const auto p = viveToMap(raw[i][0], raw[i][1]);
        assert(std::fabs(p.first-grid[i][0]) < 1e-6);
        assert(std::fabs(p.second-grid[i][1]) < 1e-6);
        assert(mapToVive(grid[i][0],grid[i][1]) == std::make_pair(raw[i][0],raw[i][1]));
    }
    for (int x=1050; x<8000; x+=100) for (int y=1050; y<8000; y+=100) {
        const auto rawPoint=mapToVive(x,y);
        const auto p=viveToMap(rawPoint.first,rawPoint.second);
        assert(int((p.first-1000)/100)==(x-1000)/100);
        assert(int((p.second-1000)/100)==(y-1000)/100);
    }
    // Heading must work at different locations, not just at the field center.
    for (int x=2000; x<7000; x+=1000) for (int y=2000; y<7000; y+=1000) {
        const auto back=mapToVive(x,y);
        const auto east=mapToVive(x+300,y);
        const auto north=mapToVive(x,y+300);
        assert(std::fabs(viveFieldHeading(back.first,back.second,east.first,east.second)) < 1);
        assert(std::fabs(viveFieldHeading(back.first,back.second,north.first,north.second)-90) < 1);
    }
    assert(std::isnan(viveFieldHeading(4000,4000,4000,4000)));
}
