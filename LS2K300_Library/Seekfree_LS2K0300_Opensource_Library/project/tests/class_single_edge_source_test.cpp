#include <cassert>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

static std::string read_file(const char* path)
{
    std::ifstream in(path);
    assert(in.good());

    std::ostringstream buffer;
    buffer << in.rdbuf();
    return buffer.str();
}

static bool contains(const std::string& text, const char* pattern)
{
    return text.find(pattern) != std::string::npos;
}

int main(int argc, char** argv)
{
    assert(argc == 2);
    const std::string image_cpp = read_file(argv[1]);

    assert(!contains(image_cpp, "class_turn_angle_"));
    assert(!contains(image_cpp, "g_class_turn_"));
    assert(!contains(image_cpp, "CLASS_TURN_ANGLE_"));
    assert(!contains(image_cpp, "update_class_turn_gyro_integrator_2ms"));
    assert(!contains(image_cpp, "consume_class_turn_gyro_delta_deg"));

    assert(contains(image_cpp, "g_task_mode == TASK_MODE_LEFT"));
    assert(contains(image_cpp, "g_preview_source_mode = PREVIEW_SOURCE_LEFT_EDGE"));
    assert(contains(image_cpp, "g_task_mode == TASK_MODE_RIGHT"));
    assert(contains(image_cpp, "g_preview_source_mode = PREVIEW_SOURCE_RIGHT_EDGE"));

    std::cout << "class single-edge source checks passed\n";
    return 0;
}
