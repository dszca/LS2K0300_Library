#include <cassert>
#include <fstream>
#include <sstream>
#include <string>

int main(int argc, char** argv)
{
    assert(argc == 2);

    std::ifstream image_cpp(argv[1]);
    assert(image_cpp.good());

    std::ostringstream content;
    content << image_cpp.rdbuf();
    assert(content.str().find("uint8_t g_class_detour_enable = 1;") != std::string::npos);
    return 0;
}
