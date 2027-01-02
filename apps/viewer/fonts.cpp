#include "fonts.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

// The toolkit keeps the interface of a font reader internal. Written against the
// pinned version (ADR 0017).
#include <imgui.h>
#include <imgui_internal.h>

// Made from apps/viewer/fonts by embed_fonts.cmake when the program is built.
namespace viewer::font_data
{
extern const unsigned char regular[];
extern const std::size_t regular_size;
extern const unsigned char medium[];
extern const std::size_t medium_size;
extern const unsigned char semi_bold[];
extern const std::size_t semi_bold_size;
} // namespace viewer::font_data

namespace viewer
{
namespace
{
// In Inter a 1 is narrower than a 4, and digits of one width are an option that the
// toolkit cannot turn on. So this reader wraps its own and gives 0 to 9 one cell as
// wide as the widest of them, with the digit in the middle. A number that changes then
// stays where it is, in every text and field.
bool load_glyph(ImFontAtlas* atlas, ImFontConfig* source, ImFontBaked* baked, void* data,
                ImWchar character, ImFontGlyph* glyph, float* advance)
{
    const ImFontLoader* const inner = ImFontAtlasGetFontLoaderForStbTruetype();
    if (character < '0' || character > '9')
    {
        return inner->FontBakedLoadGlyph(atlas, source, baked, data, character, glyph, advance);
    }
    float cell = 0.0F;
    for (ImWchar digit = '0'; digit <= '9'; ++digit)
    {
        float width = 0.0F;
        inner->FontBakedLoadGlyph(atlas, source, baked, data, digit, nullptr, &width);
        cell = std::max(cell, width);
    }
    if (advance != nullptr)
    {
        *advance = cell;
        return true;
    }
    if (!inner->FontBakedLoadGlyph(atlas, source, baked, data, character, glyph, nullptr))
    {
        return false;
    }
    const float shift = std::round((cell - glyph->AdvanceX) * 0.5F);
    glyph->X0 += shift;
    glyph->X1 += shift;
    glyph->AdvanceX = cell;
    return true;
}
} // namespace

void add_fonts()
{
    static const ImFontLoader loader = [] {
        ImFontLoader wrapped = *ImFontAtlasGetFontLoaderForStbTruetype();
        wrapped.Name = "digits of one width";
        wrapped.FontBakedLoadGlyph = load_glyph;
        return wrapped;
    }();
    struct Source
    {
        const unsigned char* data;
        std::size_t size;
    };
    const std::array<Source, 3> sources{
        Source{font_data::regular, font_data::regular_size},
        Source{font_data::medium, font_data::medium_size},
        Source{font_data::semi_bold, font_data::semi_bold_size}};
    ImFontAtlas& fonts = *ImGui::GetIO().Fonts;
    fonts.Clear();
    for (const Source& source : sources)
    {
        ImFontConfig config;
        config.FontLoader = &loader;
        config.FontDataOwnedByAtlas = false;
        // The toolkit takes the data as its own to change, and never does.
        fonts.AddFontFromMemoryTTF(const_cast<unsigned char*>(source.data),
                                   static_cast<int>(source.size), 0.0F, &config);
    }
    fonts.AddFontDefaultVector();
    // What it has no letter for, as in a comment in another language, comes from Inter.
    ImFontConfig rest;
    rest.MergeMode = true;
    rest.FontDataOwnedByAtlas = false;
    fonts.AddFontFromMemoryTTF(const_cast<unsigned char*>(sources.front().data),
                               static_cast<int>(sources.front().size), 0.0F, &rest);
}

ImFont* font(Weight weight)
{
    return ImGui::GetIO().Fonts->Fonts[static_cast<int>(weight)];
}
} // namespace viewer
