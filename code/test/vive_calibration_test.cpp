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
    for (int x=1000+MAP_VIVE_UNITS_PER_CELL/2; x<8000; x+=MAP_VIVE_UNITS_PER_CELL) for (int y=1000+MAP_VIVE_UNITS_PER_CELL/2; y<8000; y+=MAP_VIVE_UNITS_PER_CELL) {
        const auto rawPoint=mapToVive(x,y);
        const auto p=viveToMap(rawPoint.first,rawPoint.second);
        assert(int((p.first-1000)/MAP_VIVE_UNITS_PER_CELL)==(x-1000)/MAP_VIVE_UNITS_PER_CELL);
        assert(int((p.second-1000)/MAP_VIVE_UNITS_PER_CELL)==(y-1000)/MAP_VIVE_UNITS_PER_CELL);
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
    // Build measured receiver baselines for known chassis headings across the field.
    for (double angle : {-179.0, -90.0, 0.0, 90.0, 179.0}) {
        const double radians = angle*3.14159265358979323846/180;
        const double dx = 27*std::cos(radians)+44*std::sin(radians);
        const double dy = 27*std::sin(radians)-44*std::cos(radians);
        for (double u : {0.2, 0.5, 0.8}) {
            const auto back = projectVivePoint(UNIT_TO_VIVE, u, 0.5);
            const auto front = projectVivePoint(UNIT_TO_VIVE,
                u+dx/MAP_FIELD_LENGTH_MM, 0.5+dy/MAP_FIELD_WIDTH_MM);
            const double heading = viveRobotFieldHeading(back.first, back.second, front.first, front.second);
            assert(std::fabs(std::remainder(heading-angle, 360.0)) < 1e-8);
        }
    }
    assert(std::isnan(viveRobotFieldHeading(4000,4000,4000,4000)));
}
