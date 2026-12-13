// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2018 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Alessandro Tasora
// =============================================================================

#ifndef CHARCHIVEXML_H
#define CHARCHIVEXML_H

#include "chrono/serialization/ChArchive.h"
#include <iostream>
#include <fstream>
#include <stack>

#include "chrono_thirdparty/rapidxml/rapidxml.hpp"

namespace chrono {

/// Class for serializing objects into XML archives.
class ChApi ChArchiveOutXML : public ChArchiveOut {
  public:
    using ChArchiveOut::out;  // un-hide the ChArchiveOut::out overloads not overridden here

    ChArchiveOutXML(std::ostream& stream_out, bool full_precision = true);

    virtual ~ChArchiveOutXML();

    void indent();

    virtual void out(ChValueSpecific<bool> bVal);
    virtual void out(ChValueSpecific<int> bVal);
    virtual void out(ChValueSpecific<double> bVal);
    virtual void out(ChValueSpecific<float> bVal);
    virtual void out(ChValueSpecific<unsigned int> bVal);
    virtual void out(ChValueSpecific<unsigned long> bVal);
    virtual void out(ChValueSpecific<unsigned long long> bVal);
    virtual void out(ChValueSpecific<ChEnumMapperBase> bVal);

    virtual void out(ChValueSpecific<char> bVal);
    virtual void out(ChValueSpecific<const char*> bVal);
    virtual void out(ChValueSpecific<std::string> bVal);

    virtual void out_array_pre(ChValue& bVal, size_t msize);
    virtual void out_array_between(ChValue& bVal, size_t msize);
    virtual void out_array_end(ChValue& bVal, size_t msize);

    /// For custom c++ objects:
    virtual void out(ChValue& bVal, bool tracked, size_t obj_ID);

    virtual void out_ref(ChValue& bVal, bool already_inserted, size_t obj_ID, size_t ext_ID);

  protected:
    const bool m_full_precision;
    int tablevel;
    std::ostream& m_ostream;
    std::stack<int> nitems;
    std::stack<bool> is_array;
};

/// Class for deserializing from XML archives.
class ChApi ChArchiveInXML : public ChArchiveIn {
  public:
    ChArchiveInXML(std::istream& stream_in);

    virtual ~ChArchiveInXML();

    rapidxml::xml_node<>* GetValueFromNameOrArray(const std::string& mname);

    virtual bool in(ChValueSpecific<bool> bVal) override;
    virtual bool in(ChValueSpecific<int> bVal) override;
    virtual bool in(ChValueSpecific<double> bVal) override;
    virtual bool in(ChValueSpecific<float> bVal) override;
    virtual bool in(ChValueSpecific<char> bVal) override;
    virtual bool in(ChValueSpecific<unsigned int> bVal) override;
    virtual bool in(ChValueSpecific<std::string> bVal) override;
    virtual bool in(ChValueSpecific<unsigned long> bVal) override;
    virtual bool in(ChValueSpecific<unsigned long long> bVal) override;
    virtual bool in(ChValueSpecific<ChEnumMapperBase> bVal) override;

    /// For wrapping arrays and lists
    virtual bool in_array_pre(const std::string& name, size_t& msize) override;
    virtual void in_array_between(const std::string& name) override;

    virtual void in_array_end(const std::string& name) override;

    /// For custom c++ objects:
    virtual bool in(ChValueSpecific<ChFunctorArchiveIn> bVal) override;

    /// For objects to construct, return non-null ptr if new object, return null ptr if just reused obj
    virtual bool in_ref(ChValueSpecific<ChFunctorArchiveIn> bVal, void** ptr, std::string& true_classname) override;

    virtual bool TryTolerateMissingTokens(bool try_tolerate) override;

  protected:
    void token_notfound(const std::string& mname);

    std::istream& m_istream;
    rapidxml::xml_document<> document;
    rapidxml::xml_node<>* level;
    std::stack<rapidxml::xml_node<>*> levels;
    std::stack<bool> is_array;
    std::stack<int> array_index;

    std::vector<char> buffer;  // needed: rapidxml is a in-place parser
};

}  // end namespace chrono

#endif
