#pragma once

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <tuple>
#include <utility>

#include "file.hpp"

namespace malloy::gltf::detail
{
inline std::size_t size_of(std::int32_t component)
{
    switch (component)
    {
    case TG3_COMPONENT_TYPE_BYTE:
    case TG3_COMPONENT_TYPE_UNSIGNED_BYTE:
        return 1;
    case TG3_COMPONENT_TYPE_SHORT:
    case TG3_COMPONENT_TYPE_UNSIGNED_SHORT:
        return 2;
    case TG3_COMPONENT_TYPE_UNSIGNED_INT:
    case TG3_COMPONENT_TYPE_FLOAT:
        return 4;
    default:
        return 0;
    }
}

template <typename T>
T raw(const std::uint8_t* at)
{
    T out;
    std::memcpy(&out, at, sizeof out); // the file is little-endian, as every platform here is
    return out;
}

// A list of numbers in the file: `width` of them for each place. Every read stays inside the
// file, since open() asked about the whole range.
class Numbers
{
public:
    static Numbers open(const tg3_model& file, std::int32_t index, std::size_t width)
    {
        if (index < 0 || static_cast<std::uint32_t>(index) >= file.accessors_count)
        {
            throw Refused{cut_short};
        }
        const tg3_accessor& own = file.accessors[index];
        Numbers out;
        out.width_ = width;
        out.component_ = own.component_type;
        out.normalized_ = own.normalized != 0;
        out.count_ = own.count;
        const std::size_t item = size_of(own.component_type) * width;
        if (item == 0 || width_of(own.type) != width)
        {
            throw Refused{cut_short};
        }
        if (own.buffer_view >= 0)
        {
            std::tie(out.data_, out.stride_) =
                block(file, own.buffer_view, own.byte_offset, own.count, item, true);
        }
        if (own.sparse.is_sparse != 0)
        {
            const auto changed = static_cast<std::uint64_t>(std::max(own.sparse.count, 0));
            out.sparse_component_ = own.sparse.indices.component_type;
            const std::size_t one = size_of(out.sparse_component_);
            if (one == 0 || out.sparse_component_ == TG3_COMPONENT_TYPE_FLOAT)
            {
                throw Refused{cut_short};
            }
            out.changed_ = changed;
            out.where_ = block(file, own.sparse.indices.buffer_view,
                               own.sparse.indices.byte_offset, changed, one, false)
                             .first;
            out.instead_ = block(file, own.sparse.values.buffer_view,
                                 own.sparse.values.byte_offset, changed, item, false)
                               .first;
        }
        return out;
    }

    std::uint64_t count() const { return count_; }

    // What one number takes, in reads: a list with changed places is searched for each.
    std::uint64_t cost() const
    {
        return 1 + 2 * static_cast<std::uint64_t>(std::bit_width(changed_));
    }

    Real get(std::uint64_t place, std::size_t i) const
    {
        const std::uint8_t* at = data_ == nullptr ? nullptr : data_ + place * stride_;
        if (changed_ > 0)
        {
            at = changed(place, at);
        }
        return at == nullptr ? 0.0 : number(at + i * size_of(component_));
    }

    Vec3 vec3(std::uint64_t place) const { return {get(place, 0), get(place, 1), get(place, 2)}; }

    std::uint32_t index(std::uint64_t place) const
    {
        return static_cast<std::uint32_t>(get(place, 0));
    }

    bool whole() const
    {
        return !normalized_ && (component_ == TG3_COMPONENT_TYPE_UNSIGNED_BYTE ||
                                component_ == TG3_COMPONENT_TYPE_UNSIGNED_SHORT ||
                                component_ == TG3_COMPONENT_TYPE_UNSIGNED_INT);
    }

private:
    static std::size_t width_of(std::int32_t type)
    {
        switch (type)
        {
        case TG3_TYPE_SCALAR:
            return 1;
        case TG3_TYPE_VEC2:
            return 2;
        case TG3_TYPE_VEC3:
            return 3;
        case TG3_TYPE_VEC4:
            return 4;
        case TG3_TYPE_MAT4:
            return 16;
        default:
            return 0;
        }
    }

    // Where a list of `count` items begins and how far apart they are. The reader has asked
    // about these ranges too, and nothing here relies on that.
    static std::pair<const std::uint8_t*, std::size_t>
    block(const tg3_model& file, std::int32_t index, std::uint64_t offset, std::uint64_t count,
          std::size_t item, bool strided)
    {
        if (index < 0 || static_cast<std::uint32_t>(index) >= file.buffer_views_count)
        {
            throw Refused{cut_short};
        }
        const tg3_buffer_view& own = file.buffer_views[index];
        if (own.buffer < 0 || static_cast<std::uint32_t>(own.buffer) >= file.buffers_count)
        {
            throw Refused{cut_short};
        }
        const tg3_span_u8& bytes = file.buffers[own.buffer].data;
        const std::uint64_t stride = strided && own.byte_stride != 0 ? own.byte_stride : item;
        const std::uint64_t have = bytes.data == nullptr ? 0 : bytes.count;
        if (own.byte_offset > have || own.byte_length > have - own.byte_offset ||
            offset > own.byte_length || count > have ||
            (count > 0 && (count - 1) * stride + item > own.byte_length - offset))
        {
            throw Refused{cut_short};
        }
        return {bytes.data == nullptr ? nullptr : bytes.data + own.byte_offset + offset,
                static_cast<std::size_t>(stride)};
    }

    // The value that replaces the one of a place, when the file has one. Their places go up.
    const std::uint8_t* changed(std::uint64_t place, const std::uint8_t* otherwise) const
    {
        std::uint64_t low = 0;
        std::uint64_t high = changed_;
        const auto at = [&](std::uint64_t i)
        {
            return static_cast<std::uint64_t>(
                plain_number(where_ + i * size_of(sparse_component_), sparse_component_));
        };
        while (low < high)
        {
            const std::uint64_t middle = low + (high - low) / 2;
            if (at(middle) < place)
            {
                low = middle + 1;
            }
            else
            {
                high = middle;
            }
        }
        return low < changed_ && at(low) == place ? instead_ + low * size_of(component_) * width_
                                                  : otherwise;
    }

    static Real plain_number(const std::uint8_t* at, std::int32_t component)
    {
        switch (component)
        {
        case TG3_COMPONENT_TYPE_BYTE:
            return raw<std::int8_t>(at);
        case TG3_COMPONENT_TYPE_UNSIGNED_BYTE:
            return raw<std::uint8_t>(at);
        case TG3_COMPONENT_TYPE_SHORT:
            return raw<std::int16_t>(at);
        case TG3_COMPONENT_TYPE_UNSIGNED_SHORT:
            return raw<std::uint16_t>(at);
        case TG3_COMPONENT_TYPE_UNSIGNED_INT:
            return raw<std::uint32_t>(at);
        default:
            return raw<float>(at);
        }
    }

    // A whole number that stands for a part of 1 (section 3.11).
    Real number(const std::uint8_t* at) const
    {
        const Real value = plain_number(at, component_);
        if (!normalized_)
        {
            return value;
        }
        switch (component_)
        {
        case TG3_COMPONENT_TYPE_BYTE:
            return std::max(value / 127.0, -1.0);
        case TG3_COMPONENT_TYPE_UNSIGNED_BYTE:
            return value / 255.0;
        case TG3_COMPONENT_TYPE_SHORT:
            return std::max(value / 32767.0, -1.0);
        case TG3_COMPONENT_TYPE_UNSIGNED_SHORT:
            return value / 65535.0;
        default:
            return value;
        }
    }

    const std::uint8_t* data_{nullptr}; // none: all are 0
    std::size_t stride_{0};
    std::uint64_t count_{0};
    std::size_t width_{1};
    std::int32_t component_{0};
    bool normalized_{false};
    std::uint64_t changed_{0};
    const std::uint8_t* where_{nullptr};
    const std::uint8_t* instead_{nullptr};
    std::int32_t sparse_component_{0};
};
} // namespace malloy::gltf::detail
