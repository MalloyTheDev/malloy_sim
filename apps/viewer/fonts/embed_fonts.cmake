# Writes the three fonts of apps/viewer/fonts as arrays into one C++ file, so that the
# program carries them (ADR 0023).
#
#   cmake -DFONTS=<apps/viewer/fonts> -DOUTPUT=<file.cpp> -P embed_fonts.cmake
cmake_minimum_required(VERSION 3.21)

set(text "#include <cstddef>\n\nnamespace viewer::font_data\n{\n")
foreach(font IN ITEMS "regular|Inter-Regular.ttf" "medium|Inter-Medium.ttf"
                      "semi_bold|Inter-SemiBold.ttf")
    string(REPLACE "|" ";" font "${font}")
    list(GET font 0 name)
    list(GET font 1 file)
    file(READ "${FONTS}/${file}" bytes HEX)
    string(LENGTH "${bytes}" digits)
    math(EXPR size "${digits} / 2")
    string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," bytes "${bytes}")
    string(REGEX REPLACE "((0x[0-9a-f][0-9a-f],)(0x[0-9a-f][0-9a-f],)(0x[0-9a-f][0-9a-f],)(0x[0-9a-f][0-9a-f],)(0x[0-9a-f][0-9a-f],)(0x[0-9a-f][0-9a-f],)(0x[0-9a-f][0-9a-f],)(0x[0-9a-f][0-9a-f],))"
                         "\\1\n" bytes "${bytes}")
    string(APPEND text "extern const unsigned char ${name}[];\n"
                       "const unsigned char ${name}[] = {\n${bytes}};\n"
                       "extern const std::size_t ${name}_size;\n"
                       "const std::size_t ${name}_size = ${size};\n\n")
endforeach()
string(APPEND text "} // namespace viewer::font_data\n")
file(WRITE "${OUTPUT}" "${text}")
