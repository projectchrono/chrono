// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2014 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================

#include "chrono/core/ChClassFactory.h"

#include <vector>

namespace chrono {

/// Access the unique class factory here. It is unique even
/// between dll boundaries. It is allocated the 1st time it is called, if null.

ChClassFactory* ChClassFactory::GetGlobalClassFactory() {
    static ChClassFactory* mfactory = 0;
    if (!mfactory)
        mfactory = new ChClassFactory;
    return mfactory;
}

/// Delete the global class factory
void ChClassFactory::DisposeGlobalClassFactory() {
    delete ChClassFactory::GetGlobalClassFactory();
}

/////////////// ChCastingMap ///////////////
ChCastingMap::ChCastingMap(const std::string& from,
                           const std::type_index& from_ti,
                           const std::string& to,
                           const std::type_index& to_ti,
                           conv_ptr_fun_type conv_ptr_fun,
                           conv_shptr_fun_type conv_shptr_fun) {
    ChCastingMap::AddCastingFunction(from, from_ti, to, to_ti, conv_ptr_fun, conv_shptr_fun);
}

ChCastingMap::ChCastingMap(const std::string& from,
                           const std::type_index& from_ti,
                           const std::string& to,
                           const std::type_index& to_ti,
                           conv_ptr_fun_type conv_ptr_fun,
                           conv_shptr_fun_type conv_shptr_fun,
                           conv_ptr_fun_type reverse_ptr_fun,
                           conv_shptr_fun_type reverse_shptr_fun) {
    ChCastingMap::AddCastingFunction(from, from_ti, to, to_ti, conv_ptr_fun, conv_shptr_fun, reverse_ptr_fun, reverse_shptr_fun);
}

ChCastingMap::conv_map_type& ChCastingMap::getCastingMap() {
    static ChCastingMap::conv_map_type casting_map;
    return casting_map;
}

ChCastingMap::ti_map_type& ChCastingMap::getTypeIndexMap() {
    static ChCastingMap::ti_map_type typeindex_map;
    return typeindex_map;
}

ChCastingMap::name_ti_map_type& ChCastingMap::getNameTypeIndexMap() {
    static ChCastingMap::name_ti_map_type name_typeindex_map;
    return name_typeindex_map;
}

std::string ChCastingMap::GetClassnameFromPtrTypeindex(std::type_index typeindex) {
    const auto& typeindex_map = ChCastingMap::getTypeIndexMap();
    auto found = typeindex_map.find(typeindex);
    return found == typeindex_map.end() ? std::string() : found->second;
}

template <typename Pointer>
Pointer ChCastingMap::_convert(const std::type_index& from, const std::type_index& to, Pointer vptr, bool& success, bool strict) {
    if (from == to) {
        success = true;
        return vptr;
    }

    auto apply = [](const conv_fun_type& conversion, const Pointer& ptr) {
        if constexpr (std::is_pointer<Pointer>::value) {
            return conversion.conv_ptr_fun(ptr);
        } else {
            return conversion.conv_shptr_fun(ptr);
        }
    };

    auto& casting_map = ChCastingMap::getCastingMap();
    auto from_it = casting_map.find(from);
    if (from_it != casting_map.end()) {
        auto direct = from_it->second.find(to);
        if (direct != from_it->second.end() && (strict || !direct->second.strict_only)) {
            success = true;
            return apply(direct->second, vptr);
        }
    }

    std::vector<std::pair<std::type_index, Pointer>> pending;
    std::vector<std::pair<std::type_index, Pointer>> visited;
    std::vector<Pointer> results;
    pending.emplace_back(from, vptr);

    while (!pending.empty()) {
        auto current = std::move(pending.back());
        pending.pop_back();

        bool seen = false;
        for (const auto& state : visited) {
            if (state.first == current.first && state.second == current.second) {
                seen = true;
                break;
            }
        }
        if (seen)
            continue;
        visited.push_back(current);

        auto outgoing = casting_map.find(current.first);
        if (outgoing == casting_map.end())
            continue;

        for (const auto& edge : outgoing->second) {
            if (!strict && edge.second.strict_only)
                continue;

            Pointer converted = apply(edge.second, current.second);
            if (!converted)
                continue;

            if (edge.first == to) {
                bool duplicate = false;
                for (const auto& result : results) {
                    if (result == converted) {
                        duplicate = true;
                        break;
                    }
                }
                if (!duplicate)
                    results.push_back(converted);
                continue;
            }

            auto next = std::make_pair(edge.first, converted);
            seen = false;
            for (const auto& state : visited) {
                if (state.first == next.first && state.second == next.second) {
                    seen = true;
                    break;
                }
            }
            if (!seen)
                pending.push_back(std::move(next));
        }
    }

    success = results.size() == 1;
    return success ? results.front() : vptr;
}

void* ChCastingMap::Convert(const std::string& from, const std::string& to, void* vptr) {
    if (from == to)
        return vptr;

    const auto& name_map = ChCastingMap::getNameTypeIndexMap();
    auto from_it = name_map.find(from);
    auto to_it = name_map.find(to);
    if (from_it == name_map.end() || to_it == name_map.end())
        return vptr;

    bool success = false;
    return ChCastingMap::_convert(from_it->second, to_it->second, vptr, success, false);
}

void* ChCastingMap::Convert(const std::string& from, const std::type_index& to_ti, void* vptr) {
    std::string to = ChCastingMap::GetClassnameFromPtrTypeindex(to_ti);
    if (to.empty() || from == to)
        return vptr;

    const auto& name_map = ChCastingMap::getNameTypeIndexMap();
    auto from_it = name_map.find(from);
    if (from_it == name_map.end())
        return vptr;

    bool success = false;
    return ChCastingMap::_convert(from_it->second, to_ti, vptr, success, false);
}

void* ChCastingMap::Convert(const std::type_index& from_ti, const std::string& to, void* vptr) {
    std::string from = ChCastingMap::GetClassnameFromPtrTypeindex(from_ti);
    if (from.empty() || from == to)
        return vptr;

    const auto& name_map = ChCastingMap::getNameTypeIndexMap();
    auto to_it = name_map.find(to);
    if (to_it == name_map.end())
        return vptr;

    bool success = false;
    return ChCastingMap::_convert(from_ti, to_it->second, vptr, success, false);
}

void* ChCastingMap::Convert(const std::type_index& from_ti, const std::type_index& to_ti, void* vptr) {
    bool success = false;
    return ChCastingMap::_convert(from_ti, to_ti, vptr, success, false);
}

std::shared_ptr<void> ChCastingMap::Convert(const std::string& from, const std::string& to, std::shared_ptr<void> vptr) {
    if (from == to)
        return vptr;

    const auto& name_map = ChCastingMap::getNameTypeIndexMap();
    auto from_it = name_map.find(from);
    auto to_it = name_map.find(to);
    if (from_it == name_map.end() || to_it == name_map.end())
        return vptr;

    bool success = false;
    return ChCastingMap::_convert(from_it->second, to_it->second, std::move(vptr), success, false);
}

std::shared_ptr<void> ChCastingMap::Convert(const std::string& from, const std::type_index& to_ti, std::shared_ptr<void> vptr) {
    std::string to = ChCastingMap::GetClassnameFromPtrTypeindex(to_ti);
    if (to.empty() || from == to)
        return vptr;

    const auto& name_map = ChCastingMap::getNameTypeIndexMap();
    auto from_it = name_map.find(from);
    if (from_it == name_map.end())
        return vptr;

    bool success = false;
    return ChCastingMap::_convert(from_it->second, to_ti, std::move(vptr), success, false);
}

std::shared_ptr<void> ChCastingMap::Convert(const std::type_index& from_ti, const std::string& to, std::shared_ptr<void> vptr) {
    std::string from = ChCastingMap::GetClassnameFromPtrTypeindex(from_ti);
    if (from.empty() || from == to)
        return vptr;

    const auto& name_map = ChCastingMap::getNameTypeIndexMap();
    auto to_it = name_map.find(to);
    if (to_it == name_map.end())
        return vptr;

    bool success = false;
    return ChCastingMap::_convert(from_ti, to_it->second, std::move(vptr), success, false);
}

std::shared_ptr<void> ChCastingMap::Convert(const std::type_index& from_ti, const std::type_index& to_ti, std::shared_ptr<void> vptr) {
    bool success = false;
    return ChCastingMap::_convert(from_ti, to_ti, std::move(vptr), success, false);
}

void* ChCastingMap::TryConvert(const std::type_index& from_ti, const std::type_index& to_ti, void* vptr) {
    if (!vptr || from_ti == to_ti)
        return vptr;

    bool success = false;
    void* converted = ChCastingMap::_convert(from_ti, to_ti, vptr, success, true);
    return success ? converted : nullptr;
}

void ChCastingMap::AddCastingFunction(const std::string& from,
                                      const std::type_index& from_ti,
                                      const std::string& to,
                                      const std::type_index& to_ti,
                                      conv_ptr_fun_type conv_ptr_fun,
                                      conv_shptr_fun_type conv_shptr_fun) {
    ChCastingMap::AddCastingFunction(from, from_ti, to, to_ti, conv_ptr_fun, conv_shptr_fun, {}, {});
}

void ChCastingMap::AddCastingFunction(const std::string& from,
                                      const std::type_index& from_ti,
                                      const std::string& to,
                                      const std::type_index& to_ti,
                                      conv_ptr_fun_type conv_ptr_fun,
                                      conv_shptr_fun_type conv_shptr_fun,
                                      conv_ptr_fun_type reverse_ptr_fun,
                                      conv_shptr_fun_type reverse_shptr_fun) {
    ChCastingMap::getCastingMap()[from_ti][to_ti] = {conv_ptr_fun, conv_shptr_fun, false};
    ChCastingMap::getTypeIndexMap()[from_ti] = from;
    ChCastingMap::getTypeIndexMap()[to_ti] = to;
    ChCastingMap::getNameTypeIndexMap().insert_or_assign(from, from_ti);
    ChCastingMap::getNameTypeIndexMap().insert_or_assign(to, to_ti);

    if (reverse_ptr_fun && reverse_shptr_fun)
        ChCastingMap::getCastingMap()[to_ti][from_ti] = {reverse_ptr_fun, reverse_shptr_fun, true};
}

void ChCastingMap::PrintCastingFunctions() {
    for (const auto& from : ChCastingMap::getCastingMap()) {
        for (const auto& to : from.second) {
            std::cout << ChCastingMap::GetClassnameFromPtrTypeindex(from.first) << " -> " << ChCastingMap::GetClassnameFromPtrTypeindex(to.first) << std::endl;
        }
    }
}

}  // end namespace chrono
