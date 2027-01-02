#pragma once

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <span>
#include <string>
#include <string_view>

#include <malloy/gltf/gltf.hpp>

#include "tinygltf.hpp"

// A file as the outside reader gives it, and what goes before and after that: nothing that is
// not asked about first, and every fault in words for a person.
namespace malloy::gltf::detail
{
inline constexpr std::size_t max_name = 200; // bytes, as a scene takes

inline constexpr const char* cut_short =
    "This file is cut short or damaged. Export or download it again.";
inline constexpr const char* too_much = "This file needs too much memory to be opened.";

// What ends the reading, with the sentence for it.
struct Refused
{
    std::string why;
};

std::string_view view(const tg3_str& text);
// One line that any part of the program can show and keep.
std::string plain(const tg3_str& text, std::size_t longest = max_name);

// --- What a file adds to the format (section 3.12). Nothing where it is not there ---

const tg3_value* extension(const tg3_extras_ext& of, std::string_view name);
const tg3_value* field(const tg3_value* of, std::string_view name);
Real number_in(const tg3_value* value, Real otherwise);
Real number_in(const tg3_value* list, std::uint32_t place, Real otherwise);
std::int32_t index_in(const tg3_value* value); // a place in one of the file's lists, or -1

// Asked before the reader sees anything: what kind of file it is, how large its text, and that
// it has one text and one block of numbers at most (section 4.4). Gives what the file says is
// its own, without bytes that somebody added behind it.
std::span<const std::uint8_t> check_outside(std::span<const std::uint8_t> file);

// The memory of the reader. It begins as zeros, since version 3.1.0 of tinygltf skips an entry
// of a list that is not what it should be and then looks at the place it left. And when there
// is no more of it this remembers, since the reader may leave things out and say nothing.
class Memory
{
public:
    tg3_allocator calls()
    {
        return {[](std::size_t size, void* own) { return static_cast<Memory*>(own)->give(size); },
                [](void* old, std::size_t had, std::size_t size, void* own)
                { return static_cast<Memory*>(own)->give_more(old, had, size); },
                [](void* old, std::size_t had, void* own)
                {
                    static_cast<Memory*>(own)->used_ -= had;
                    std::free(old);
                },
                this};
    }
    bool ran_out() const { return ran_out_; }

private:
    // For the lists made from the text. The text itself is read outside of this, and is short.
    static constexpr std::size_t max_memory = std::size_t{384} << 20U;

    void* give(std::size_t size)
    {
        void* out =
            size <= max_memory - used_ ? std::calloc(1, std::max<std::size_t>(size, 1)) : nullptr;
        ran_out_ = ran_out_ || out == nullptr;
        used_ += out == nullptr ? 0 : size;
        return out;
    }
    void* give_more(void* old, std::size_t had, std::size_t size)
    {
        void* out = give(size);
        if (out != nullptr && old != nullptr)
        {
            std::memcpy(out, old, std::min(had, size));
            used_ -= had;
            std::free(old);
        }
        return out;
    }

    std::size_t used_{0};
    bool ran_out_{false};
};

// The reader's model, freed with this.
class Opened
{
public:
    explicit Opened(std::span<const std::uint8_t> file)
    {
        tg3_error_stack_init(&errors_);
        tg3_parse_options options;
        tg3_parse_options_init(&options);
        options.images_as_is = 1;
        options.borrow_input_buffers = 1;
        // Past this the reader leaves things out and says nothing, so memory_ says no long before.
        options.memory.memory_budget = std::uint64_t{1} << 40U;
        options.memory.allocator = memory_.calls();
        const tg3_error_code code =
            tg3_parse_glb(&model_, &errors_, file.data(), file.size(), "", 0, &options);
        if (code != TG3_OK || tg3_errors_has_error(&errors_) != 0 || memory_.ran_out())
        {
            const std::string why = memory_.ran_out() ? std::string{too_much} : sentence(code);
            free();
            throw Refused{why};
        }
    }
    ~Opened() { free(); }
    Opened(const Opened&) = delete;
    Opened& operator=(const Opened&) = delete;
    Opened(Opened&&) = delete;
    Opened& operator=(Opened&&) = delete;

    const tg3_model& operator*() const { return model_; }

private:
    void free()
    {
        tg3_model_free(&model_);
        tg3_error_stack_free(&errors_);
    }

    std::string sentence(tg3_error_code code) const
    {
        for (std::uint32_t i = 0; i < tg3_errors_count(&errors_); ++i)
        {
            const tg3_error_entry* entry = tg3_errors_get(&errors_, i);
            if (entry != nullptr && entry->severity == TG3_SEVERITY_ERROR)
            {
                code = entry->code; // the first one is the cause
                break;
            }
        }
        switch (code)
        {
        case TG3_ERR_OUT_OF_MEMORY:
            return too_much;
        case TG3_ERR_FILE_NOT_FOUND:
        case TG3_ERR_FILE_READ:
        case TG3_ERR_EXTERNAL_RESOURCE:
        case TG3_ERR_FS_NOT_AVAILABLE:
            return "This file keeps its model in other files. Export it as one file, .glb.";
        default:
            return cut_short;
        }
    }

    Memory memory_;
    tg3_model model_{};
    tg3_error_stack errors_{};
};

// Refuses a file that says nobody can read it without something that isn't known here.
void check_needs(const tg3_model& file);
} // namespace malloy::gltf::detail
