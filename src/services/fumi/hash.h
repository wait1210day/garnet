// SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
// SPDX-License-Identifier: GPL-3.0-or-later

#ifndef GARNET_HASH_H
#define GARNET_HASH_H

#include <cstddef>
#include <cstdint>

#include "services/fumi/protocol.h"

namespace fumi
{

// 32bit FNV-1a hash
template<std::size_t N>
consteval uint32_t string_literal_hash(const char (&text)[N])
{
    uint32_t hash = 2166136261u;
    // not including '\0' at the end
    for (std::size_t i = 0; i + 1 < N; ++i)
        hash = (hash ^ static_cast<unsigned char>(text[i])) * 16777619u;
    return hash;
}

// Packed struct helps the post-processing script parsing the hash
// dict embedded in the ELF file.
template<std::size_t N>
struct [[gnu::packed]] HashDictRecord
{
    uint32_t hash;
    char text[N];
};

template<std::size_t N>
consteval HashDictRecord<N> hash_make_record(uint32_t hash, const char (&text)[N])
{
    HashDictRecord<N> record{hash, {}};
    for (std::size_t i = 0; i < N; i++)
        record.text[i] = text[i];
    return record;
}

using LiteralStrId = proto::LiteralStrId;

template<std::size_t N>
struct FixedString
{
    char value[N];

    consteval FixedString(const char (&str)[N])
    {
        for (std::size_t i = 0; i < N; ++i)
            value[i] = str[i];
    }
};

template<FixedString S>
struct LiteralRecord
{
    static constexpr uint32_t kHash = string_literal_hash(S.value);

    [[gnu::used, gnu::retain, gnu::section(".fumi.dict"), gnu::aligned(1)]]
    static constexpr auto kRecord = hash_make_record(kHash, S.value);

    // Taking &kRecord ODR-uses the static member so Clang emits it into
    // .fumi.dict even when FUMI_LITERAL_STR is evaluated in a constexpr context.
    static consteval LiteralStrId id()
    {
        (void)&kRecord;
        return LiteralStrId{kHash};
    }
};

#define FUMI_LITERAL_STR(s) (::fumi::LiteralRecord<::fumi::FixedString(s)>::id())

} // namespace fumi

#endif //GARNET_HASH_H
