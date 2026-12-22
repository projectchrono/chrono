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

#ifndef CHARCHIVE_H
#define CHARCHIVE_H

#include <string>
#include <sstream>
#include <vector>
#include <list>
#include <typeindex>
#include <type_traits>
#include <unordered_set>
#include <map>
#include <memory>
#include <algorithm>
#include <complex>
#include <functional>
#include <cstdint>

#include "chrono/core/ChApiCE.h"

#include "chrono/core/ChClassFactory.h"
#include "chrono/core/ChTemplateExpressions.h"

namespace chrono {

/// @addtogroup chrono_serialization
/// @{

// forward reference
class ChArchiveOut;
class ChArchiveIn;

/// Macro to create a ChDetect_ArchiveInConstructor that can be used in
/// templates, to select which specialized template to use
// CH_CREATE_MEMBER_DETECTOR(ArchiveInConstructor) already defined in ChClassFactory

/// Macro to create a ChDetect_ArchiveOutConstructor that can be used in
/// templates, to select which specialized template to use
// CH_CREATE_MEMBER_DETECTOR(ArchiveOutConstructor) already defined in ChClassFactory

/// Macro to create a ChDetect_ArchiveOut that can be used in
/// templates, to select which specialized template to use
// CH_CREATE_MEMBER_DETECTOR(ArchiveOut) already defined in ChClassFactory

/// Macro to create a ChDetect_ArchiveIn that can be used in
/// templates, to select which specialized template to use
// CH_CREATE_MEMBER_DETECTOR(ArchiveIn) already defined in ChClassFactory

/// Macro to create a ChDetect_ArchiveContainerName that can be used in
/// templates, to select which specialized template to use
// CH_CREATE_MEMBER_DETECTOR(ArchiveContainerName) already defined in ChClassFactory

#define MAKE_GETSET_FUNPAIR(returnType, codeGet, codeSet)                       \
    std::make_pair(std::function<returnType()>([this]() -> returnType codeGet), \
                   std::function<void(returnType)>([this](returnType val) codeSet))

/// Functor to call the ArchiveIn function for unrelated classes that
/// implemented them. This helps stripping out the templating, to make ChArchiveIn
/// easier and equipped with virtual functions.

class ChFunctorArchiveIn {
  public:
    virtual ~ChFunctorArchiveIn(){};

    /// Use this to call member function ArchiveIn.
    virtual void CallArchiveIn(ChArchiveIn& archive_in, const std::string& classname) = 0;

    virtual void CallArchiveIn(ChArchiveIn& archive_in) = 0;

    /// Use this to call
    /// - the default constructor, or,
    /// - the constructor embedded in an (optional) static member function ArchiveInConstructor, if implemented
    /// The latter is expected to a) deserialize constructor parameters, b) create a new obj as pt2Object = new
    /// myclass(params..). If classname not registered, call default constructor via new(T) or call construction via
    /// T::ArchiveInConstructor()
    virtual void CallConstructor(ChArchiveIn& archive_in, const std::string& classname) = 0;

    /// Use this to create a new object as pt2Object = new myclass(), but using the class factory for polymorphic
    /// classes. If classname not registered, creates simply via new(T).
    virtual void CallConstructorDefault(const std::string& classname) = 0;

    virtual void CallDestructor() = 0;

    /// Set the pointer (use static_cast)
    virtual void SetRawPtr(void* mptr) = 0;

    /// Get the pointer (use static_cast)
    virtual void* GetRawPtr() = 0;

    /// Tell if the pointed object is polymorphic
    virtual bool IsPolymorphic() = 0;

    /// Get the classname of the object holding the ArchiveIn function
    virtual std::type_index GetObjectPtrTypeindex() = 0;
};

template <class TClass>
class ChFunctorArchiveInSpecific : public ChFunctorArchiveIn {
  private:
    TClass* pt2Object;  // pointer to object

  public:
    // constructor - takes pointer to an object and pointer to a member
    ChFunctorArchiveInSpecific(TClass* _pt2Object) { pt2Object = _pt2Object; };

    virtual void CallArchiveIn(ChArchiveIn& archive_in) override { this->_archive_in(archive_in); }

    virtual void CallArchiveIn(ChArchiveIn& archive_in, const std::string& classname) override {
        this->_archive_in(archive_in, classname);
    }

    virtual void CallConstructor(ChArchiveIn& archive_in, const std::string& classname) override {
        throw std::runtime_error("Cannot call CallConstructor() for a constructed object.");
    }

    virtual void CallDestructor() override {
        throw std::runtime_error("Cannot call CallDestructor() for a constructed object.");
    }

    virtual void CallConstructorDefault(const std::string& classname) override {
        throw std::runtime_error("Cannot call CallConstructorDefault() for a constructed object.");
    }

    virtual void SetRawPtr(void* mptr) override {
        throw std::runtime_error("Cannot call SetRawPtr() for a constructed object.");
    }

    virtual void* GetRawPtr() override { return getVoidPointer<TClass>(pt2Object); };

    virtual bool IsPolymorphic() override {
        throw std::runtime_error("Cannot call IsPolymorphic() for a constructed object.");
    }

    virtual std::type_index GetObjectPtrTypeindex() override { return std::type_index(typeid(pt2Object)); }

  private:
    template <class Tc = TClass>
    typename enable_if<ChDetect_ArchiveIn<Tc>::value, void>::type _archive_in(ChArchiveIn& archive_in) {
        this->pt2Object->ArchiveIn(archive_in);
    }

    template <class Tc = TClass>
    typename enable_if<!ChDetect_ArchiveIn<Tc>::value, void>::type _archive_in(ChArchiveIn& archive_in) {}

    template <class Tc = TClass>
    typename enable_if<ChDetect_ArchiveIn<Tc>::value, void>::type _archive_in(ChArchiveIn& archive_in,
                                                                              const std::string& classname) {
        if (ChClassFactory::IsClassRegistered(classname))
            ChClassFactory::archive_in(classname, archive_in, pt2Object);
        else
            this->pt2Object->ArchiveIn(archive_in);
    }

    template <class Tc = TClass>
    typename enable_if<!ChDetect_ArchiveIn<Tc>::value, void>::type _archive_in(ChArchiveIn& archive_in,
                                                                               const std::string& classname) {
        if (ChClassFactory::IsClassRegistered(classname))
            ChClassFactory::archive_in(classname, archive_in, pt2Object);
    }
};

template <class TClass>
class ChFunctorArchiveInSpecificPtr : public ChFunctorArchiveIn {
  private:
    TClass** pt2Object;  // pointer to pointer to object

  public:
    // constructor - takes pointer to an object and pointer to a member
    ChFunctorArchiveInSpecificPtr(TClass** _pt2Object) { pt2Object = _pt2Object; }

    virtual void CallArchiveIn(ChArchiveIn& archive_in) override { this->_archive_in(archive_in); }

    virtual void CallArchiveIn(ChArchiveIn& archive_in, const std::string& classname) override {
        this->_archive_in(archive_in, classname);
    }

    virtual void CallConstructor(ChArchiveIn& archive_in, const std::string& classname) override {
        this->_constructor(archive_in, classname);
    }

    virtual void CallConstructorDefault(const std::string& classname) override {
        this->_constructor_default(classname);
    }

    virtual void CallDestructor() override {
        this->_destructor();
    }

    virtual void SetRawPtr(void* mptr) override { *pt2Object = static_cast<TClass*>(mptr); };

    virtual void* GetRawPtr() override { return getVoidPointer<TClass>(*pt2Object); };

    virtual bool IsPolymorphic() override { return this->_is_polymorphic(); };

    virtual std::type_index GetObjectPtrTypeindex() override { return std::type_index(typeid(*pt2Object)); };

  private:
    template <class Tc = TClass>
    typename enable_if<ChDetect_ArchiveInConstructor<Tc>::value, void>::type _constructor(
        ChArchiveIn& archive_in,
        const std::string& classname) {
        // WARNING: as for the !ChDetect_ArchiveInConstructor, checking if the class of the pointe has
        // ArchiveInConstructor, does not guarantee that a derived class might have a normal constructor (even if more
        // corner case)
        if (ChClassFactory::IsClassRegistered(classname))
            ChClassFactory::create(classname, archive_in, pt2Object);
        else
            *pt2Object = static_cast<Tc*>(Tc::ArchiveInConstructor(archive_in));
    }

    template <class Tc = TClass>
    typename enable_if<!ChDetect_ArchiveInConstructor<Tc>::value, void>::type _constructor(
        ChArchiveIn& archive_in,
        const std::string& classname) {
        // WARNING: DARIOM checking if Tc has an ArchiveInConstructor has little meaning;
        // in fact, a ChBody* will land to this function since it does not have ArchiveInConstructor,
        // however, if the ChBody* actually holds a ChBodyEasyBox, then the ArchiveInConstructor should be called
        // So, first check if the underlying object has it before rolling back to default constructor
        if (ChClassFactory::IsClassRegistered(classname))
            ChClassFactory::create(classname, archive_in, pt2Object);
        else {
            this->CallConstructorDefault(classname);
        }
    }

    template <class Tc = TClass>
    typename enable_if<std::is_polymorphic<Tc>::value, bool>::type _is_polymorphic() {
        return true;
    }

    template <class Tc = TClass>
    typename enable_if<!std::is_polymorphic<Tc>::value, bool>::type _is_polymorphic() {
        return false;
    }

    template <class Tc = TClass>
    typename enable_if<std::is_default_constructible<Tc>::value && !std::is_abstract<Tc>::value, void>::type
    _constructor_default(const std::string& classname) {
        if (ChClassFactory::IsClassRegistered(classname))
            ChClassFactory::create(classname, pt2Object);
        else
            *pt2Object = new (TClass);
    }

    template <class Tc = TClass>
    typename enable_if<std::is_default_constructible<Tc>::value && std::is_abstract<Tc>::value, void>::type
    _constructor_default(const std::string& classname) {
        if (ChClassFactory::IsClassRegistered(classname))
            ChClassFactory::create(classname, pt2Object);
        else
            throw std::runtime_error("Cannot call CallConstructorDefault(). Class  " + classname +
                                     " not registered, and is an abstract class.");
    }

    template <class Tc = TClass>
    typename enable_if<!std::is_default_constructible<Tc>::value, void>::type _constructor_default(
        const std::string& classname) {
        if (ChClassFactory::IsClassRegistered(classname))
            ChClassFactory::create(classname, pt2Object);
        else
            throw std::runtime_error("Cannot call CallConstructorDefault(). Class " + classname +
                                     " not registered, and is without default constructor.");
    }

    template <class Tc = TClass>
        void _destructor() {
            delete (*pt2Object);
    }

    template <class Tc = TClass>
    typename enable_if<ChDetect_ArchiveIn<Tc>::value, void>::type _archive_in(ChArchiveIn& archive_in) {
        (*pt2Object)->ArchiveIn(archive_in);
    }

    template <class Tc = TClass>
    typename enable_if<ChDetect_ArchiveIn<Tc>::value, void>::type _archive_in(ChArchiveIn& archive_in,
                                                                              const std::string& classname) {
        if (!classname.empty() && ChClassFactory::IsClassRegistered(classname))
            ChClassFactory::archive_in(classname, archive_in, *pt2Object);
        else
            _archive_in(archive_in);
    }

    template <class Tc = TClass>
    typename enable_if<!ChDetect_ArchiveIn<Tc>::value, void>::type _archive_in(ChArchiveIn& archive_in,
                                                                               const std::string& classname) {
        if (!classname.empty() && ChClassFactory::IsClassRegistered(classname))
            ChClassFactory::archive_in(classname, archive_in, *pt2Object);
        else {
            // do nothing
        }
    }

    // template <class Tc=TClass>
    // typename enable_if< !ChDetect_ArchiveIn<Tc>::value, void >::type
    //_archive_in(ChArchiveIn& archive_in) {
    //     //std::static_assert(true, "ArchiveIn() not provided in class to be deserialized.");
    // }
};

enum class ChCausalityType { parameter, calculatedParameter, input, output, local, independent };

enum class ChVariabilityType { constant, fixed, tunable, discrete, continuous };

template <class T>
class ChValueSpecific;

template <class T>
class _wrap_migration_container_out;
template <class T>
class _wrap_migration_container_in;
template <class T>
class _wrap_migration_object_out;
template <class T>
class _wrap_migration_object_in;
template <class T>
class _wrap_migration_traversal_out;
template <class T>
class _wrap_migration_traversal_in;
template <class T>
class _wrap_migration_traverse_element_out;
template <class T>
class _wrap_migration_traverse_element_in;

template <class T>
struct ChMigrationIsWrapper : std::false_type {};
template <class T>
struct ChMigrationIsWrapper<_wrap_migration_container_out<T>> : std::true_type {};
template <class T>
struct ChMigrationIsWrapper<_wrap_migration_container_in<T>> : std::true_type {};
template <class T>
struct ChMigrationIsWrapper<_wrap_migration_object_out<T>> : std::true_type {};
template <class T>
struct ChMigrationIsWrapper<_wrap_migration_object_in<T>> : std::true_type {};
template <class T>
struct ChMigrationIsWrapper<_wrap_migration_traversal_out<T>> : std::true_type {};
template <class T>
struct ChMigrationIsWrapper<_wrap_migration_traversal_in<T>> : std::true_type {};
template <class T>
struct ChMigrationIsWrapper<_wrap_migration_traverse_element_out<T>> : std::true_type {};
template <class T>
struct ChMigrationIsWrapper<_wrap_migration_traverse_element_in<T>> : std::true_type {};

/// Name-value pairs use the same typed wrapper for static archive dispatch and type-erased reflection.
template <class T>
using ChNameValue = ChValueSpecific<T>;

// Flag to mark a ChValueSpecific for a C++ object serialized by value but that
// that can be later referenced by pointer too.
static const char NVP_TRACK_OBJECT = (1 << 0);

// Flag to mark a ChValueSpecific for a C++ class member serialized by pointer or shared pointer,
// whose serialization could be skipped (and deserialized as nullptr) if the optional SetCutShallowPointers(true) is used.
static const char NVP_SHALLOW = (1 << 1);

// Flag to mark a ChValueSpecific for a C++ class member container (std::vector, std::unordered_map, std::list etc.),
// whose serialization could be set to zero elements if the optional SetEmptyShallowContainers(true) is used. This because
// you may want to serialize/deserialize contained items later, in incremental stages.
static const char NVP_SHALLOWCONTAINER = (1 << 2);

// Flag to mark a ChValueSpecific for a C++ class member container whose elements participate in object migration.
static const char NVP_MIGRATION = (1 << 3);

// Flag to mark a ChValueSpecific for an object or container traversed to reach nested migration members.
static const char NVP_MIGRATION_TRAVERSE = (1 << 4);

/// Base class for user-defined migration filters.
class ChApi ChMigrationFilter {
  public:
    virtual ~ChMigrationFilter() = default;
};

CH_CREATE_MEMBER_DETECTOR(TestMigrationFilter)

template <class T, class Enable = void>
struct ChMigrationElement {
    using type = T;
};

template <class T>
struct ChMigrationElement<T, std::void_t<typename T::value_type>> {
    using type = typename T::value_type;
};

template <class T>
using ChMigrationElementType = typename ChMigrationElement<T>::type;

class ChMigrationCallbackBase {
  public:
    virtual ~ChMigrationCallbackBase() = default;
};

template <class T>
class ChMigrationCallbackSpecific : public ChMigrationCallbackBase {
  public:
    std::function<void(T)> callback;
};

template <class T>
struct ChMigrationPointee {
    using type = T;
    static T& Get(T& value) { return value; }
};

template <class T>
struct ChMigrationPointee<T*> {
    using type = T;
    static T& Get(T*& value) { return *value; }
};

template <class T>
struct ChMigrationPointee<std::shared_ptr<T>> {
    using type = T;
    static T& Get(std::shared_ptr<T>& value) { return *value; }
};

template <class T>
struct ChMigrationIsSharedPtr : std::false_type {};

template <class T>
struct ChMigrationIsSharedPtr<std::shared_ptr<T>> : std::true_type {};

template <class T>
bool ChTestMigrationFilter(T& value, ChMigrationFilter* filter) {
    if (!filter)
        return true;
    if constexpr (std::is_pointer<T>::value || ChMigrationIsSharedPtr<T>::value) {
        if (!value)
            return false;
    }
    using ValueType = typename ChMigrationPointee<T>::type;
    if constexpr (ChDetect_TestMigrationFilter<ValueType>::value)
        return ChMigrationPointee<T>::Get(value).TestMigrationFilter(*filter);
    else
        return true;
}

template <class T>
int ChMigrationGetTag(T& value) {
    if constexpr (std::is_pointer<T>::value || ChMigrationIsSharedPtr<T>::value) {
        if (!value)
            return 0;
    }
    using ValueType = typename ChMigrationPointee<T>::type;
    if constexpr (ChDetect_GetTag<ValueType>::value)
        return ChMigrationPointee<T>::Get(value).GetTag();
    else
        return 0;
}


template <class T>
ChValueSpecific<T> make_ChNameValue(const std::string& auto_name,
                                const T& t,
                                const std::string& custom_name,
                                char flags = 0,
                                ChCausalityType causality = ChCausalityType::local,
                                ChVariabilityType variability = ChVariabilityType::continuous) {
    auto name = custom_name.empty() ? auto_name : custom_name;
    return ChValueSpecific<T>(name, t, flags, causality, variability);
}

template <class T>
ChValueSpecific<T> make_ChNameValue(const std::string& auto_name,
                                const T& t,
                                char flags = 0,
                                ChCausalityType causality = ChCausalityType::local,
                                ChVariabilityType variability = ChVariabilityType::continuous) {
    return ChValueSpecific<T>(auto_name, t, flags, causality, variability);
}

template <class T,
          class F,
          typename std::enable_if<std::is_invocable<F&, ChMigrationElementType<T>>::value, int>::type = 0>
ChValueSpecific<T> make_ChNameValue(const std::string& auto_name, const T& t, const std::string& custom_name, char flags,
                                    F&& callback) {
    auto value = make_ChNameValue(auto_name, t, custom_name, flags);
    value.SetMigrationCallback(std::forward<F>(callback));
    return value;
}

template <class T,
          class F,
          typename std::enable_if<std::is_invocable<F&, ChMigrationElementType<T>>::value, int>::type = 0>
ChValueSpecific<T> make_ChNameValue(const std::string& auto_name, const T& t, char flags, F&& callback) {
    auto value = make_ChNameValue(auto_name, t, flags);
    value.SetMigrationCallback(std::forward<F>(callback));
    return value;
}

// Macros to create ChValueSpecific objects easier

// utilities to avoid the ##__VA_ARGS__ that is not yet portable:
#define FIRST(...) FIRST_HELPER(__VA_ARGS__, throwaway)
#define FIRST_HELPER(first, ...) first
#define REST(...) REST_HELPER(NUM(__VA_ARGS__), __VA_ARGS__)
#define REST_HELPER(qty, ...) REST_HELPER2(qty, __VA_ARGS__)
#define REST_HELPER2(qty, ...) REST_HELPER_##qty(__VA_ARGS__)
#define REST_HELPER_ONE(first)
#define REST_HELPER_TWOORMORE(first, ...) , __VA_ARGS__
#define NUM(...) SELECT_10TH(__VA_ARGS__, TWOORMORE, TWOORMORE, TWOORMORE, TWOORMORE, TWOORMORE, TWOORMORE, TWOORMORE, TWOORMORE, ONE, throwaway)
#define SELECT_10TH(a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, ...) a10

#define STRINGIFY0(v) #v
#define STRINGIFY(v) STRINGIFY0(v)
#define CH_EXPAND(x) x
#define STRINGIFY_FIRST(first, ...) #first

/// Use this macro to mark a value, ex
///    myarchive << CHNVP (myvalue, "mnemonic name")
/// or, not providing the mnemonic name, the name will be get from the C name of the variable:
///    myarchive << CHNVP (myvalue)
#define CHNVP(...) make_ChNameValue(CH_EXPAND(STRINGIFY_FIRST(__VA_ARGS__)), FIRST(__VA_ARGS__) REST(__VA_ARGS__))

/// Bind an add/remove member function for an annotated migration container.
#define CH_MIGRATION_MEMBER(function) [this](auto value) { this->function(std::move(value)); }

///////////////////////////////

/// Class to handle C++ values of generic type using type erasure and functors.
/// For example used to call the ArchiveOut function for unrelated classes that implemented them. This helps stripping
/// out the templating, to make ChArchiveOut easier and equipped with virtual functions.
class ChValue {
  public:
    virtual ~ChValue() {}

    virtual ChValue* new_clone() = 0;

    // Type helpers

    /// Get registered name in class factory.
    /// If type is not previously registered, returns a "" string.
    /// This is platform-independent.
    virtual std::string& GetClassRegisteredName() = 0;

    /// Get class version, if class version is registered, otherwise defaults to 0.
    virtual int GetClassRegisteredVersion() = 0;

    /// Get platform-dependent typeid name of referenced data.
    virtual const char* GetTypeidName() = 0;

    /// Get platform-dependent typeid of referenced data.
    virtual const std::type_index GetTypeid() = 0;

    /// Tell if it is a null pointer.
    virtual bool IsNull() = 0;

    /// Tell if the underlying original type is polymorphic.
    virtual bool IsPolymorphic() = 0;
    /// Tell if the underlying original type is an array.
    virtual bool IsArray() = 0;
    /// Tell if the underlying original type is a class.
    virtual bool IsClass() = 0;
    /// Tell if the underlying original type is a pointer.
    virtual bool IsPointer() = 0;

    /// Access the data by a raw pointer, given as static_cast<void*>, or dynamic_cast<void*> for polymorphic
    virtual void* GetRawPtr() = 0;

    /// Get name of property
    const char* name() const { return this->_name.c_str(); }

    /// Get flags of property
    char& flags() { return this->_flags; }
    /// Get causality attribute
    const ChCausalityType& GetCausality() const { return this->_causality; }

    /// Get variability attribute
    const ChVariabilityType& GetVariability() const { return this->_variability; }

    //
    // Casting:
    //

    /// Cast the type-erased value without using exceptions.
    /// Same-type casts and downcasts to the exact most-derived type need no registration. Other upcasts, downcasts, and
    /// crosscasts require the corresponding CH_UPCASTING registrations. Return nullptr for unsupported, failed, or
    /// ambiguous conversions.
    template <typename U>
    U* PointerCast() {
        using ValueType = std::remove_cv_t<U>;
        return static_cast<U*>(this->pointer_cast(std::type_index(typeid(ValueType*)), std::type_index(typeid(ValueType))));
    }

    /// Use this to do safe dynamic cast.
    /// This uses the cast/throw trick for dynamic cast after type-erasure; note that this
    /// has performance penalty respect to usual dynamic_cast<>, which is not possible here.
    /// Note: can only upcast, but no downcast (i.e. U must be higher the TClass used
    /// when instantiating ChValueSpecific); otherwise use a later dynamic_cast<>.
    template <typename U>
    U* PointerUpCast() {
        try {
            this->thrower();
        } catch (U* ptr) {
            return static_cast<U*>(ptr);
        } catch (...) {
        }
        return 0;
    }

    //
    // Call members from names (without needing to have them in base classes)
    //

    /// Use this to call ArchiveOut member function.
    virtual void CallArchiveOut(ChArchiveOut& archive_out) = 0;

    /// Use this to call (optional) member function ArchiveOutConstructor. This is
    /// expected to serialize constructor parameters if any.
    /// If ArchiveOutConstructor is not provided, simply does nothing.
    virtual void CallArchiveOutConstructor(ChArchiveOut& archive_out) = 0;

    /// Tell if the object has the ArchiveContainerName() function; if so you might call CallArchiveContainerName
    virtual bool HasArchiveContainerName() = 0;

    /// Tell if the object has the GetTag() function; if so you might call CallGetTag
    virtual bool HasGetTag() = 0;

    /// Tell if the object has the SetTag(int) function; if so you might call CallSetTag
    virtual bool HasSetTag() = 0;

    /// Use this to call ArchiveContainerName member function, if present
    virtual std::string& CallArchiveContainerName() = 0;

    /// Use this to call GetTag() member function, if present
    virtual int CallGetTag() = 0;

    /// Use this to call GetTag(int) member function, if present
    virtual void CallSetTag(int ID) = 0;

    virtual void CallOut(ChArchiveOut& archive_out) = 0;

  protected:
    virtual void thrower() const = 0;
    virtual void* pointer_cast(const std::type_index& to_ptr_type, const std::type_index& to_object_type) = 0;

    std::string _name;
    char _flags;
    ChCausalityType _causality;
    ChVariabilityType _variability;
};

template <class TClass>
class ChValueSpecific : public ChValue {
  private:
    TClass* _ptr_to_val;  // pointer to value
    std::shared_ptr<ChMigrationCallbackBase> migration_callback;
  public:
    ChValueSpecific(const std::string& mname,
                    const TClass& mvalue,
                    char mflags = 0,
                    ChCausalityType causality = ChCausalityType::local,
                    ChVariabilityType variability = ChVariabilityType::continuous)
        : ChValueSpecific(const_cast<TClass*>(&mvalue), mname, mflags, causality, variability) {}

    ChValueSpecific(TClass& mvalp,
                    const std::string& mname,
                    char flags,
                    ChCausalityType causality = ChCausalityType::local,
                    ChVariabilityType variability = ChVariabilityType::continuous)
        : ChValueSpecific(&mvalp, mname, flags, causality, variability) {}

    ChValueSpecific(TClass* mvalp,
                    const std::string& mname,
                    char flags = 0,
                    ChCausalityType causality = ChCausalityType::local,
                    ChVariabilityType variability = ChVariabilityType::continuous)
        : _ptr_to_val(mvalp) {
        _name = mname;
        _flags = flags;
        _causality = causality;
        _variability = variability;
    }

    ChValueSpecific(const ChValueSpecific& other) = default;

    const std::string& name() const { return this->_name; }

    TClass& value() const { return *(this->_ptr_to_val); }

    const TClass& const_value() const { return *(this->_ptr_to_val); }

    template <class F>
    void SetMigrationCallback(F&& callback) {
        using ElementType = ChMigrationElementType<TClass>;
        auto holder = std::make_shared<ChMigrationCallbackSpecific<ElementType>>();
        holder->callback = std::forward<F>(callback);
        migration_callback = std::move(holder);
    }

    std::function<void(ChMigrationElementType<TClass>)> GetMigrationCallback() const {
        using ElementType = ChMigrationElementType<TClass>;
        auto holder = std::static_pointer_cast<ChMigrationCallbackSpecific<ElementType>>(migration_callback);
        return holder ? holder->callback : std::function<void(ElementType)>();
    }

    virtual ChValue* new_clone() override { return new ChValueSpecific<TClass>(*this); }

    virtual std::string& GetClassRegisteredName() override {
        static std::string nostring("");
        if (!_ptr_to_val) {
            return nostring;
        }
        return ChClassFactory::IsClassRegistered(std::type_index(typeid(*_ptr_to_val))) ? ChClassFactory::GetClassTagName(std::type_index(typeid(*_ptr_to_val))) : nostring;
    }

    virtual int GetClassRegisteredVersion() override { return chrono::class_factory::ChClassVersion<TClass>::version; }

    virtual const std::type_index GetTypeid() override { return std::type_index(typeid(TClass)); }

    virtual const char* GetTypeidName() override { return GetTypeid().name(); }

    virtual bool IsNull() override { return (_ptr_to_val == 0); };

    virtual void* GetRawPtr() override { return getVoidPointer<TClass>(_ptr_to_val); };

    virtual bool IsPolymorphic() override { return std::is_polymorphic<TClass>::value; };

    virtual bool IsArray() override { return std::is_array<TClass>::value; };

    virtual bool IsClass() override { return std::is_class<TClass>::value; };

    virtual bool IsPointer() override { return std::is_pointer<TClass>::value; };

    virtual bool HasArchiveContainerName() override { return this->_has_get_name_string(); };

    virtual bool HasGetTag() override { return this->_has_get_tag(); };

    virtual bool HasSetTag() override { return this->_has_set_tag(); };

    virtual std::string& CallArchiveContainerName() override { return this->_get_name_string(); }

    virtual void CallArchiveOut(ChArchiveOut& archive_out) override { this->_archive_out(archive_out); }

    virtual void CallArchiveOutConstructor(ChArchiveOut& archive_out) override { this->_archive_out_constructor(archive_out); }

    virtual int CallGetTag() override { return this->_get_tag(); }

    virtual void CallSetTag(int ID) override { this->_set_tag(ID); }

    virtual void CallOut(ChArchiveOut& archive_out) override;

  private:
    virtual void thrower() const override { throw static_cast<TClass*>(_ptr_to_val); }

    void* pointer_cast(const std::type_index& to_ptr_type, const std::type_index& to_object_type) override {
        if (!_ptr_to_val)
            return nullptr;
        if constexpr (std::is_polymorphic<TClass>::value) {
            if (std::type_index(typeid(*_ptr_to_val)) == to_object_type)
                return const_cast<void*>(dynamic_cast<const void*>(_ptr_to_val));
        }
        return ChCastingMap::TryConvert(std::type_index(typeid(TClass*)), to_ptr_type, const_cast<void*>(static_cast<const void*>(_ptr_to_val)));
    }

    template <class Tc = TClass>
    typename enable_if<ChDetect_ArchiveOutConstructor<Tc>::value, void>::type _archive_out_constructor(ChArchiveOut& archive_out) {
        // while TClass refers to the type of the pointer
        // the underlying object might be of a more derived type
        // GetClassRegisteredName() will retrieve the most derived type
        std::string classname = GetClassRegisteredName();
        if (ChClassFactory::IsClassRegistered(classname))
            ChClassFactory::archive_out_constructor(classname, archive_out, _ptr_to_val);
        else {
            this->_ptr_to_val->ArchiveOutConstructor(archive_out);
        }
    }

    template <class Tc = TClass>
    typename enable_if<!ChDetect_ArchiveOutConstructor<Tc>::value, void>::type _archive_out_constructor(
        ChArchiveOut& archive_out) {
        std::string classname = GetClassRegisteredName();
        if (ChClassFactory::IsClassRegistered(classname))
            ChClassFactory::archive_out_constructor(classname, archive_out, _ptr_to_val);
        else {
            // do nothing
        }
    }

    template <class Tc = TClass>
    typename enable_if<ChDetect_ArchiveOut<Tc>::value, void>::type _archive_out(ChArchiveOut& archive_out) {
        std::string classname = GetClassRegisteredName();
        if (ChClassFactory::IsClassRegistered(classname))
            ChClassFactory::archive_out(classname, archive_out, _ptr_to_val);
        else {
            this->_ptr_to_val->ArchiveOut(archive_out);
        }
        // also here we might want to check if some derived class had implemented ArchiveOut
    }

    template <class Tc = TClass>
    typename enable_if<!ChDetect_ArchiveOut<Tc>::value, void>::type _archive_out(ChArchiveOut& archive_out) {
        std::string classname = GetClassRegisteredName();
        if (ChClassFactory::IsClassRegistered(classname))
            ChClassFactory::archive_out(classname, archive_out, _ptr_to_val);
        else {
            // do nothing
        }
    }

    template <class Tc = TClass>
    typename enable_if<ChDetect_GetTag<Tc>::value, int>::type _get_tag() {
        return this->_ptr_to_val->GetTag();
    }

    template <class Tc = TClass>
    typename enable_if<!ChDetect_GetTag<Tc>::value, int>::type _get_tag() {
        throw(std::exception()); // should not be called.
    }

    template <class Tc = TClass>
    typename enable_if<ChDetect_SetTag<Tc>::value, void>::type _set_tag(int ID) {
        this->_ptr_to_val->SetTag(ID);
    }

    template <class Tc = TClass>
    typename enable_if<!ChDetect_SetTag<Tc>::value, void>::type _set_tag(int ID) {
        throw(std::exception()); // should not be called.
    }

    template <class Tc = TClass>
    typename enable_if<ChDetect_ArchiveContainerName<Tc>::value, bool>::type _has_get_name_string() {
        return true;
    }

    template <class Tc = TClass>
    typename enable_if<!ChDetect_ArchiveContainerName<Tc>::value, bool>::type _has_get_name_string() {
        return false;  // nothing to do if not provided
    }

    template <class Tc = TClass>
    typename enable_if<ChDetect_GetTag<Tc>::value, bool>::type _has_get_tag() {
        return true;
    }

    template <class Tc = TClass>
    typename enable_if<!ChDetect_GetTag<Tc>::value, bool>::type _has_get_tag() {
        return false;  // nothing to do if not provided
    }

    template <class Tc = TClass>
    typename enable_if<ChDetect_SetTag<Tc>::value, bool>::type _has_set_tag() {
        return true;
    }

    template <class Tc = TClass>
    typename enable_if<!ChDetect_SetTag<Tc>::value, bool>::type _has_set_tag() {
        return false;  // nothing to do if not provided
    }

    template <class Tc = TClass>
    typename enable_if<ChDetect_ArchiveContainerName<Tc>::value, std::string&>::type _get_name_string() {
        return this->_ptr_to_val->ArchiveContainerName();
    }

    template <class Tc = TClass>
    typename enable_if<!ChDetect_ArchiveContainerName<Tc>::value, std::string&>::type _get_name_string() {
        static std::string nostring("");
        return nostring;  // nothing to do if not provided
    }
};

/// Class for mapping enums to ChValueSpecific pairs that contain a 'readable' ascii string of the selected enum.
/// This could be used when streaming from/to human readable formats such as JSON or XML or ascii dumps.
class ChEnumMapperBase {
  public:
    ChEnumMapperBase() {}

    virtual int GetValueAsInt() = 0;
    virtual void SetValueAsInt(const int mval) = 0;

    virtual std::string GetValueAsString() = 0;
    virtual bool SetValueAsString(const std::string& mname) = 0;
};

template <class Te>
class ChEnumNamePair {
  public:
    ChEnumNamePair(const std::string& mname, Te menumid) : name(mname), enumid(menumid) {}

    std::string name;
    Te enumid;
};

template <class Te>
class ChEnumMapper : public ChEnumMapperBase {
  public:
    ChEnumMapper() : value_ptr(0) {
        enummap = std::shared_ptr<std::vector<ChEnumNamePair<Te>>>(new std::vector<ChEnumNamePair<Te>>);
    }

    ChEnumMapper(std::shared_ptr<std::vector<ChEnumNamePair<Te>>> mmap) : value_ptr(0), enummap(mmap) {}

    virtual ~ChEnumMapper() {}

    void AddMapping(const std::string& name, Te enumid) {
        ChEnumNamePair<Te> mpair(name, enumid);
        enummap->push_back(mpair);
    }
    void AddMapping(const std::string& auto_name, Te enumid, const std::string& custom_name) {
        auto name = custom_name.empty() ? auto_name : custom_name;
        ChEnumNamePair<Te> mpair(name, enumid);
        enummap->push_back(mpair);
    }

    Te& Value() { return *value_ptr; }

    virtual int GetValueAsInt() override { return static_cast<int>(*value_ptr); }
    virtual void SetValueAsInt(const int mval) override { *value_ptr = static_cast<Te>(mval); }

    virtual std::string GetValueAsString() override {
        for (size_t i = 0; i < enummap->size(); ++i) {
            if (enummap->at(i).enumid == *value_ptr)
                return enummap->at(i).name;
        }
        // not found, just string as number:
        return std::to_string(GetValueAsInt());
    }

    virtual bool SetValueAsString(const std::string& mname) override {
        for (size_t i = 0; i < enummap->size(); ++i) {
            if (enummap->at(i).name == mname) {
                *value_ptr = enummap->at(i).enumid;
                return true;
            }
        }
        // try to find from integer:
        int numb;
        std::istringstream mstream(mname);
        mstream >> numb;
        if (mstream.fail())
            return false;

        // Set value from number
        SetValueAsInt(numb);
        return true;
    }

    Te* value_ptr;

  protected:
    std::shared_ptr<std::vector<ChEnumNamePair<Te>>> enummap;
};

/// Three macros to simplify the use of enum mapper.
/// Use them always in sequence, with nothing else in between.
/// Possibly, use them in cpp, right before where you implement ArchiveIN ad ArchiveOUT.
/// Otherwise, these can be used in a header file, right after the enum definition,
/// also if inside a class definition, in case you do not have a cpp and just inlined ArchiveIN/OUT.
/// Example:
///
/// enum eChMyenum {
///           ATHLETIC = 0,
///           SKINNY = 3,
///           FAT
///   };
///
///  CH_ENUM_MAPPER_BEGIN(MyEnum_mapper, eChMyenum);
///   CH_ENUM_VAL(ATHLETIC);
///   CH_ENUM_VAL(SKINNY);
///   CH_ENUM_VAL(FAT, "fatty");  // overrides the "FAT" mapped string with "fatty"
///  CH_ENUM_MAPPER_END(MyEnum_mapper);
///
/// After this, you have an object called "MyEnum_mapper", inherited
/// from MyEnum_mapper_class, and you can use it for converting enums from/to strings
/// when doing ArchiveIN/ArchiveOUT, as in  

#define CH_ENUM_MAPPER_BEGIN(__mymapper_name, __enum_type)            \
    class __mymapper_name##_class : public ChEnumMapper<__enum_type> { \
      public:                                                          \
        using enum_T = __enum_type;                                    \
        ChEnumMapper<__enum_type>& operator()(__enum_type& mval) {     \
            this->value_ptr = &mval;                                   \
            return *this;                                              \
        }                                                              \
        __mymapper_name##_class() {
#define CH_ENUM_VAL(...) this->AddMapping(CH_EXPAND(STRINGIFY_FIRST(__VA_ARGS__)), FIRST(enum_T::__VA_ARGS__) REST(__VA_ARGS__));

#define CH_ENUM_MAPPER_END(__mymapper_name)                 \
    }                                                        \
    }                                                        \
    ; /* trick to allow using macros also inside classes: */ \
    struct __mymapper_name##_t {                             \
        inline static __mymapper_name##_class val;           \
    };                                                       \
    static constexpr auto& __mymapper_name = __mymapper_name##_t::val;   



//
// Wrapper class to ease the archival of std::pair
//

template <class T, class Tv>
class _wrap_pair {
  public:
    _wrap_pair(std::pair<T, Tv>& apair) { _wpair = &apair; }
    void ArchiveOut(ChArchiveOut& archive_out) {
        archive_out << CHNVP(_wpair->first, "first");
        archive_out << CHNVP(_wpair->second, "second");
    }
    void ArchiveIn(ChArchiveIn& archive_in) {
        archive_in >> CHNVP(_wpair->first, "first");
        archive_in >> CHNVP(_wpair->second, "second");
    }

  private:
    std::pair<T, Tv>* _wpair;
};

//
// Wrapper class to ease the archival of std::complex
//

template <class T>
class _wrap_complex {
  public:
    _wrap_complex(std::complex<T>& cplx) { m_cplx = &cplx; }
    void ArchiveOut(ChArchiveOut& archive_out) {
        archive_out << CHNVP(m_cplx->real(), "real");
        archive_out << CHNVP(m_cplx->imag(), "imag");
    }
    void ArchiveIn(ChArchiveIn& archive_in) {
        T val;
        archive_in >> CHNVP(val, "real");
        m_cplx->real(val);
        archive_in >> CHNVP(val, "imag");
        m_cplx->imag(val);
    }

  private:
    std::complex<T>* m_cplx;
};

/// Base class for archives with pointers to shared objects.
class ChApi ChArchive {
  protected:
    bool cluster_class_versions;

    std::unordered_map<std::type_index, int> class_versions;

    bool use_versions;

  public:
    ChArchive();

    virtual ~ChArchive(){};

    /// Turn off version info in archives.
    /// By default, version numbers are saved in archives
    /// Either save/load both with version info, or not, do not mix because it could give problems in binary archives.
    void SetUseVersions(bool muse);

    /// If true, the version number is not saved in each class.
    /// Rather, it is saved only the first time that class is encountered.
    /// The same setting must be used for both serialization and deserialization.
    void SetClusterClassVersions(bool mcl);
};

/// Base class for serializing into archives.
class ChApi ChArchiveOut : public ChArchive {
  protected:
    std::unordered_map<void*, size_t> internal_ptr_id;
    size_t currentID;

    std::unordered_map<void*, size_t> external_ptr_id;

    std::unordered_set<size_t> external_tags;

    std::unordered_set<void*> cut_pointers;

    bool cut_all_pointers;
    bool cut_shallow_pointers;
    bool empty_shallow_containers;
    bool use_gettag_as_id;

    bool migration_mode = false;
    bool migration_payload = false;
    bool defer_migration_removals = false;
    ChMigrationFilter* filter_is_in_source = nullptr;
    ChMigrationFilter* filter_is_in_destination = nullptr;
    std::vector<std::function<void()>> migration_removals;
    std::vector<ChValue*> migration_owners;
    std::vector<unsigned int> migration_ordinals;

  public:
    ChArchiveOut() {
        cut_all_pointers = false;
        cut_shallow_pointers = false;
        empty_shallow_containers = false;
        use_gettag_as_id = false;

        internal_ptr_id.clear();
        internal_ptr_id[nullptr] = (0);  // ID=0 -> null pointer.
        currentID = 1000000000;  // start with 1e9 offset to avoid overlapping with user defined if GetTag() is used
    };

    virtual ~ChArchiveOut(){};

    /// If you enable  SetCutAllPointers(true), no serialization happens for
    /// objects referenced via pointers. This can be useful to save a single object,
    /// regardless of the fact that it contains pointers to other 'children' objects.
    /// For a more fine grained control on cutting the propagation of serialization 
    /// through pointers, one could also consider SetCutShallowPointers() or CutPointers().
    /// Cut pointers are turned into null pointers.
    void SetCutAllPointers(bool mcut) { this->cut_all_pointers = mcut; }

    /// If you enable  SetCutShallowPointers(true), no serialization happens for
    /// objects referenced via pointers that were marked with the NVP_SHALLOW flag
    /// in the CHNVP macro, ex: 
    ///    archive_out << CHNVP(m_body,"my_body",NPV_SHALLOW);
    /// This can be useful to save a single object, regardless of the fact that it 
    /// contains pointers to other 'children' objects. 
    /// Default behaviour is SetCutShallowPointers(false), so serialization is
    /// propagated also to the pointers, even if marked as NPV_SHALLOW.
    /// Cut pointers are turned into null pointers.
    void SetCutShallowPointers(bool mcut) { this->cut_shallow_pointers = mcut; }

    /// Access the container of pointers that must not be serialized.
    /// This is in case SetCutAllPointers(true) is too extreme. So you can
    /// selectively 'cut' the network of pointers when serializing an object that
    /// has a network of sub objects. Works also for shared pointers, but remember to store
    /// the embedded pointer, not the shared pointer itself. For instance:
    ///    myarchive.CutPointers().insert(my_raw_pointer); // normal pointers
    ///    myarchive.CutPointers().insert(my_shared_pointer.get());  // shared pointers
    /// The cut pointers are serialized as null pointers.
    std::unordered_set<void*>& CutPointers() { return cut_pointers; }

    /// Use the following to declare pointer(s) that must not be serialized
    /// but rather be 'unbind' and be saved just as unique IDs.
    /// Note, the IDs can be whatever integer > 0. Use unique IDs per each pointer.
    /// Note, the same IDs must be used when de-serializing pointers in ArchiveIn.
    template <typename Ty>
    void UnbindExternalPointer(Ty* mptr, size_t ID) { external_ptr_id[getVoidPointer<Ty>(mptr)] = ID; }


    /// Use the following to declare pointer(s) that must not be serialized
    /// but rather be 'unbind' and be saved just as unique IDs.
    /// Note, the IDs can be whatever integer > 0. Use unique IDs per each pointer.
    /// Note, the same IDs must be used when de-serializing pointers in ArchiveIn.
    template <typename Ty>
    void UnbindExternalPointer(std::shared_ptr<Ty> mptr, size_t ID) { external_ptr_id[getVoidPointer<Ty>(mptr.get())] = ID; }


    /// Access the map of pointer(s) that must not be serialized
    /// but rather be 'unbind' and be saved just as unique IDs.
    std::unordered_map<void*, size_t>& ExternalPointersMap() { return external_ptr_id;  }

    /// Access the map of tags for whom pointer must not be serialized
    /// but rather be 'unbind' and be saved just as unique IDs (their tags). Objects 
    /// need to implement the GetTag() function to leverage this feature.
    std::unordered_set<size_t>& ExternalTags() { return external_tags; }

    /// If you enable  SetEmptyShallowContainers(true), no serialization happens for
    /// objects inside containers (std::list, std::vector, std::unordered_map etc) that
    /// are marked as NVP_SHALLOWCONTAINER flag in the CHNVP macro, ex: 
    ///    archive_out << CHNVP(m_vector,"my_vector",NVP_SHALLOWCONTAINER);
    /// This can be useful to save a single object, regardless of the fact that it 
    /// contains pointers to other 'children' objects in containers. 
    /// Default behaviour is SetEmptyShallowContainers(false), so serialization is
    /// propagated also to objects in containers, even if marked as NVP_SHALLOWCONTAINER.
    /// Shallow containers, when this function is turned on, are not filled when deserialized.
    void SetEmptyShallowContainers(bool mcut) { this->empty_shallow_containers = mcut; }

    /// When deserializing N pointers to the same object, an ID is used in the archive to 
    /// mark the object, and the N pointers just serialize such ID. By default the ID is an
    /// incremental number managed by this archive. Optionally, turning SetGetTagAsID(true), 
    /// if some object implement a int GetTag() function, such tag ID is used instead (saved
    /// with negative sign to avoid overlapping with the default behavior for objects not 
    /// implementing the GetTag function). 
    /// This makes things easier when using UnbindExternalPointer and RebindExternalPointer. 
    /// Warning! If so, check your objects do not have a same tag, and never use 0 as tag.
    void SetUseGetTagAsID(bool mt) { this->use_gettag_as_id = mt; }

    void SetFilterIsInSource(ChMigrationFilter& filter) { filter_is_in_source = &filter; }
    void SetFilterIsInDestination(ChMigrationFilter& filter) { filter_is_in_destination = &filter; }

    bool IsMigration() const { return migration_mode; }
    bool IsMigrationSelection() const { return migration_mode && !migration_payload; }

    void SetDeferMigrationRemovals(bool defer) { defer_migration_removals = defer; }

    void CommitMigrationRemovals() {
        auto removals = std::move(migration_removals);
        migration_removals.clear();
        for (auto removal = removals.rbegin(); removal != removals.rend(); ++removal)
            (*removal)();
    }

    void DiscardMigrationRemovals() { migration_removals.clear(); }

    template <class T>
    void MigrateOut(T& root, const std::string& name = "root") {
        const bool old_mode = migration_mode;
        const bool old_payload = migration_payload;
        const bool old_tag_ids = use_gettag_as_id;
        const size_t old_removal_count = migration_removals.size();
        migration_mode = true;
        migration_payload = false;
        use_gettag_as_id = true;
        try {
            ChValueSpecific<T> root_value(name, root);
            this->out(root_value);
        } catch (...) {
            migration_removals.resize(old_removal_count);
            migration_mode = old_mode;
            migration_payload = old_payload;
            use_gettag_as_id = old_tag_ids;
            throw;
        }
        migration_mode = old_mode;
        migration_payload = old_payload;
        use_gettag_as_id = old_tag_ids;
        if (!defer_migration_removals)
            CommitMigrationRemovals();
    }

  protected:
    void PushMigrationOwner(ChValue& value) {
        migration_owners.push_back(&value);
        migration_ordinals.push_back(0);
    }

    void PopMigrationOwner() {
        migration_owners.pop_back();
        migration_ordinals.pop_back();
    }

    int CurrentMigrationOwnerTag() const {
        if (migration_owners.empty() || !migration_owners.back()->HasGetTag())
            return 0;
        return migration_owners.back()->CallGetTag();
    }

    unsigned int NextMigrationOrdinal() {
        if (migration_ordinals.empty())
            return 0;
        return ++migration_ordinals.back();
    }

  public:
    /// Find a pointer in pointer map: eventually add it to map if it
    /// was not previously inserted. Returns already_stored=false if was
    /// already inserted. Return 'obj_ID' offset in vector in any case.
    /// For null pointers, always return 'already_stored'=true, and 'obj_ID'=0.
    void PutPointer(ChValue& val, bool& already_stored, size_t& obj_ID);

  public:
    //---------------------------------------------------
    // INTERFACES - to be implemented by children classes
    //

    // for integral types:
    virtual void out(ChValueSpecific<bool> bVal) = 0;
    virtual void out(ChValueSpecific<int> bVal) = 0;
    virtual void out(ChValueSpecific<double> bVal) = 0;
    virtual void out(ChValueSpecific<float> bVal) = 0;
    virtual void out(ChValueSpecific<char> bVal) = 0;
    virtual void out(ChValueSpecific<unsigned int> bVal) = 0;
    virtual void out(ChValueSpecific<std::string> bVal) = 0;
    virtual void out(ChValueSpecific<unsigned long> bVal) = 0;
    virtual void out(ChValueSpecific<unsigned long long> bVal) = 0;
    virtual void out(ChValueSpecific<ChEnumMapperBase> bVal) = 0;

    // handling methods (only for in-memory dump)
    template <class T>
    using FunGetSet = std::pair<std::function<T(void)>, std::function<void(T)>>;

    virtual void out(ChValueSpecific<FunGetSet<bool>>) const {}
    virtual void out(ChValueSpecific<FunGetSet<int>>) const {}
    virtual void out(ChValueSpecific<FunGetSet<double>>) const {}
    virtual void out(ChValueSpecific<FunGetSet<float>>) const {}
    virtual void out(ChValueSpecific<FunGetSet<char>>) const {}
    virtual void out(ChValueSpecific<FunGetSet<unsigned int>>) const {}
    virtual void out(ChValueSpecific<FunGetSet<const char*>>) const {}
    virtual void out(ChValueSpecific<FunGetSet<unsigned long>>) const {}
    virtual void out(ChValueSpecific<FunGetSet<unsigned long long>>) const {}

    // for custom C++ objects - see 'wrapping' trick below
    virtual void out(ChValue& bVal, bool tracked, size_t obj_ID) = 0;

    // for pointed objects
    virtual void out_ref(ChValue& bVal, bool already_inserted, size_t obj_ID, size_t ext_ID) = 0;

    // for objects pointed by a std::shared_ptr (defaults to out_ref, enough for most 
    // serializer heads - see template void out(ChValueSpecific<std::shared_ptr<T>> bVal) below)
    virtual void out_ref_sharedptr(ChValue& bVal_wrapped, std::shared_ptr<void>, bool already_inserted, size_t obj_ID, size_t ext_ID) {
        return out_ref(bVal_wrapped, already_inserted, obj_ID, ext_ID);
    }

    // for wrapping arrays and lists
    virtual void out_array_pre(ChValue& bVal, size_t msize) = 0;
    virtual void out_array_between(ChValue& bVal, size_t msize) = 0;
    virtual void out_array_end(ChValue& bVal, size_t msize) = 0;

    template <class Container>
    void MigrateContainerOut(ChValueSpecific<Container> bVal, const std::string& array_name) {
        size_t selected_count = 0;
        for (auto& element : bVal.value()) {
            if (ChTestMigrationFilter(element, filter_is_in_destination))
                ++selected_count;
        }
        ChValueSpecific<Container> array_value(array_name, bVal.value(), bVal.flags());
        this->out_array_pre(array_value, selected_count);
        size_t output_index = 0;
        for (auto iterator = bVal.value().begin(); iterator != bVal.value().end(); ++iterator) {
            auto& element = *iterator;
            const bool in_destination = ChTestMigrationFilter(element, filter_is_in_destination);
            const bool in_source = ChTestMigrationFilter(element, filter_is_in_source);
            if (in_destination) {
                migration_payload = true;
                try {
                    ChValueSpecific<typename Container::value_type> array_element(std::to_string(output_index), element);
                    this->out(array_element);
                } catch (...) {
                    migration_payload = false;
                    throw;
                }
                migration_payload = false;
                this->out_array_between(array_value, selected_count);
                ++output_index;
            }
            if (!in_source) {
                auto callback = bVal.GetMigrationCallback();
                if (callback) {
                    typename Container::value_type element_copy = element;
                    migration_removals.emplace_back(
                        [callback, element_copy]() mutable { callback(std::move(element_copy)); });
                } else {
                    Container* container = &bVal.value();
                    migration_removals.emplace_back(
                        [container, iterator]() mutable { container->erase(iterator); });
                }
            }
        }
        this->out_array_end(array_value, selected_count);
    }

    template <class T>
    void MigrateTraverseObjectOut(T& value, const std::string& name) {
        using ValueType = typename ChMigrationPointee<T>::type;
        ChValueSpecific<ValueType> object_value(name, ChMigrationPointee<T>::Get(value));
        this->out_object(object_value);
    }

    template <class Container>
    void MigrateTraversalOut(ChValueSpecific<Container> bVal, const std::string& array_name) {
        ChValueSpecific<Container> array_value(array_name, bVal.value(), bVal.flags());
        this->out_array_pre(array_value, bVal.value().size());
        size_t index = 0;
        for (auto& element : bVal.value()) {
            _wrap_migration_traverse_element_out<typename Container::value_type> wrapper(element);
            ChValueSpecific<_wrap_migration_traverse_element_out<typename Container::value_type>> wrapped(
                std::to_string(index), wrapper);
            this->out_object(wrapped);
            this->out_array_between(array_value, bVal.value().size());
            ++index;
        }
        this->out_array_end(array_value, bVal.value().size());
    }

    //---------------------------------------------------

    // trick to wrap enum mappers:
    template <class T>
    void out(ChValueSpecific<ChEnumMapper<T>> bVal) {
        ChValueSpecific<ChEnumMapperBase> tmpnv(bVal.name(), bVal.value(), bVal.flags(), bVal.GetCausality(), bVal.GetVariability());
        this->out(tmpnv);
    }

    // trick to wrap C++ fixed-size arrays:
    template <class T, size_t N>
    void out(ChValueSpecific<T[N]> bVal) {
        size_t arraysize = sizeof(bVal.value()) / sizeof(T);
        if (this->empty_shallow_containers && (bVal.flags() & NVP_SHALLOWCONTAINER)) {
            this->out_array_pre(bVal, 0);
            this->out_array_end(bVal, 0);
            return;
        }
        this->out_array_pre(bVal, arraysize);
        for (size_t i = 0; i < arraysize; ++i) {
            ChValueSpecific<T> array_val(std::to_string(i), bVal.value()[i]);
            this->out(array_val);
            this->out_array_between(bVal, arraysize);
        }
        this->out_array_end(bVal, arraysize);
    }

    // trick to wrap std::vector container
    template <class T>
    void out(ChValueSpecific<std::vector<T>> bVal) {
        if (IsMigrationSelection() && (bVal.flags() & NVP_MIGRATION)) {
            _wrap_migration_container_out<std::vector<T>> wrapper(bVal, CurrentMigrationOwnerTag(), NextMigrationOrdinal());
            ChValueSpecific<_wrap_migration_container_out<std::vector<T>>> wrapped(bVal.name(), wrapper);
            this->out_object(wrapped);
            return;
        }
        if (IsMigrationSelection() && (bVal.flags() & NVP_MIGRATION_TRAVERSE)) {
            _wrap_migration_traversal_out<std::vector<T>> wrapper(bVal, CurrentMigrationOwnerTag(), NextMigrationOrdinal());
            ChValueSpecific<_wrap_migration_traversal_out<std::vector<T>>> wrapped(bVal.name(), wrapper);
            this->out_object(wrapped);
            return;
        }
        if (this->empty_shallow_containers && (bVal.flags() & NVP_SHALLOWCONTAINER)) {
            this->out_array_pre(bVal, 0);
            this->out_array_end(bVal, 0);
            return;
        }
        this->out_array_pre(bVal, bVal.value().size());
        for (size_t i = 0; i < bVal.value().size(); ++i) {
            ChValueSpecific<T> array_val(std::to_string(i), bVal.value()[i]);
            this->out(array_val);
            this->out_array_between(bVal, bVal.value().size());
        }
        this->out_array_end(bVal, bVal.value().size());
    }

    // trick to wrap std::list container
    template <class T>
    void out(ChValueSpecific<std::list<T>> bVal) {
        if (IsMigrationSelection() && (bVal.flags() & NVP_MIGRATION)) {
            _wrap_migration_container_out<std::list<T>> wrapper(bVal, CurrentMigrationOwnerTag(), NextMigrationOrdinal());
            ChValueSpecific<_wrap_migration_container_out<std::list<T>>> wrapped(bVal.name(), wrapper);
            this->out_object(wrapped);
            return;
        }
        if (IsMigrationSelection() && (bVal.flags() & NVP_MIGRATION_TRAVERSE)) {
            _wrap_migration_traversal_out<std::list<T>> wrapper(bVal, CurrentMigrationOwnerTag(), NextMigrationOrdinal());
            ChValueSpecific<_wrap_migration_traversal_out<std::list<T>>> wrapped(bVal.name(), wrapper);
            this->out_object(wrapped);
            return;
        }
        if (this->empty_shallow_containers && (bVal.flags() & NVP_SHALLOWCONTAINER)) {
            this->out_array_pre(bVal, 0);
            this->out_array_end(bVal, 0);
            return;
        }
        this->out_array_pre(bVal, bVal.value().size());
        typename std::list<T>::iterator iter;
        size_t i = 0;
        for (iter = bVal.value().begin(); iter != bVal.value().end(); ++iter, ++i) {
            ChValueSpecific<T> array_val(std::to_string(i), (*iter));
            this->out(array_val);
            this->out_array_between(bVal, bVal.value().size());
        }
        this->out_array_end(bVal, bVal.value().size());
    }

    // trick to wrap std::pair container
    template <class T, class Tv>
    void out(ChValueSpecific<std::pair<T, Tv>> bVal) {
        _wrap_pair<T, Tv> mpair(bVal.value());
        ChValueSpecific<_wrap_pair<T, Tv>> pair_val(bVal.name(), mpair);
        this->out(pair_val);
    }

    // trick to wrap std::complex container
    template <class T>
    void out(ChValueSpecific<std::complex<T>> bVal) {
        _wrap_complex<T> cplx(bVal.value());
        ChValueSpecific<_wrap_complex<T>> cplx_val(bVal.name(), cplx);
        this->out(cplx_val);
    }

    // trick to wrap std::unordered_map container
    template <class T, class Tv>
    void out(ChValueSpecific<std::unordered_map<T, Tv>> bVal) {
        if (this->empty_shallow_containers && (bVal.flags() & NVP_SHALLOWCONTAINER)) {
            this->out_array_pre(bVal, 0);
            this->out_array_end(bVal, 0);
            return;
        }
        this->out_array_pre(bVal, bVal.value().size());
        int i = 0;
        for (auto it = bVal.value().begin(); it != bVal.value().end(); ++it) {
            // The key type must be const. Dereferencing the iterator yields std::pair<const T, Tv>&;
            // declaring the ChValueSpecific with a non-const key instead converts, which materializes a
            // temporary pair that is destroyed at the end of this statement. ChValueSpecific keeps only a
            // raw pointer to its value, so the next line would then read freed memory. Do not
            // "simplify" the const away.
            ChValueSpecific<std::pair<const T, Tv>> array_key(std::to_string(i), (*it));
            this->out(array_key);
            this->out_array_between(bVal, bVal.value().size());
            ++i;
        }
        this->out_array_end(bVal, bVal.value().size());
    }

    // trick to wrap std::unordered_set container
    template <class T>
    void out(ChValueSpecific<std::unordered_set<T>> bVal) {
        if (this->empty_shallow_containers && (bVal.flags() & NVP_SHALLOWCONTAINER)) {
            this->out_array_pre(bVal, 0);
            this->out_array_end(bVal, 0);
            return;
        }
        this->out_array_pre(bVal, bVal.value().size());
        int i = 0;
        for (auto it = bVal.value().begin(); it != bVal.value().end(); ++it) {
            ChValueSpecific<T> array_key(std::to_string(i), (*it));
            this->out(array_key);
            this->out_array_between(bVal, bVal.value().size());
            ++i;
        }
        this->out_array_end(bVal, bVal.value().size());
    }

    // trick to wrap std::map container
    template <class T, class Tv>
    void out(ChValueSpecific<std::map<T, Tv>> bVal) {
        if (this->empty_shallow_containers && (bVal.flags() & NVP_SHALLOWCONTAINER)) {
            this->out_array_pre(bVal, 0);
            this->out_array_end(bVal, 0);
            return;
        }
        this->out_array_pre(bVal, bVal.value().size());
        int i = 0;
        for (auto it = bVal.value().begin(); it != bVal.value().end(); ++it) {
            // See the note in the std::unordered_map overload above: the const on the key is what
            // keeps this binding to the real map element instead of to a temporary copy.
            ChValueSpecific<std::pair<const T, Tv>> array_key(std::to_string(i), (*it));
            this->out(array_key);
            this->out_array_between(bVal, bVal.value().size());
            ++i;
        }
        this->out_array_end(bVal, bVal.value().size());
    }

    // trick to call out_ref on std::shared_ptr
    template <class T>
    void out(ChValueSpecific<std::shared_ptr<T>> bVal) {
        if (IsMigrationSelection() && (bVal.flags() & NVP_MIGRATION_TRAVERSE)) {
            _wrap_migration_object_out<std::shared_ptr<T>> wrapper(bVal, CurrentMigrationOwnerTag(), NextMigrationOrdinal());
            ChValueSpecific<_wrap_migration_object_out<std::shared_ptr<T>>> wrapped(bVal.name(), wrapper);
            this->out_object(wrapped);
            return;
        }
        T* mptr = bVal.value().get();
        void* idptr = getVoidPointer<T>(mptr);

        if (this->cut_all_pointers || this->cut_pointers.find(idptr) != this->cut_pointers.end() || (this->cut_shallow_pointers && (bVal.flags() & NVP_SHALLOW)))
            return;

        bool already_stored = false;
        size_t obj_ID = 0;
        size_t ext_ID = 0;
        ChValueSpecific<T> specVal(mptr, bVal.name(), bVal.flags(), bVal.GetCausality(), bVal.GetVariability());
        if (this->external_ptr_id.find(idptr) != this->external_ptr_id.end()) {
            already_stored = true;
            ext_ID = external_ptr_id[idptr];
        }
        if (mptr && this->external_tags.size()) {
            if (specVal.HasGetTag())
                if (this->external_tags.find(specVal.CallGetTag()) != this->external_tags.end()) {
                    already_stored = true;
                    ext_ID = specVal.CallGetTag();
                }
        }
        if (!already_stored) {
            PutPointer(specVal, already_stored, obj_ID);
        }
        PushMigrationOwner(specVal);
        try {
            this->out_ref_sharedptr(specVal, std::shared_ptr<void>(bVal.value(), idptr), already_stored, obj_ID, ext_ID);
        } catch (...) {
            PopMigrationOwner();
            throw;
        }
        PopMigrationOwner();
    }

    // trick to call out_ref on raw pointers:
    template <class T>
    void out(ChValueSpecific<T*> bVal) {
        if (IsMigrationSelection() && (bVal.flags() & NVP_MIGRATION_TRAVERSE)) {
            _wrap_migration_object_out<T*> wrapper(bVal, CurrentMigrationOwnerTag(), NextMigrationOrdinal());
            ChValueSpecific<_wrap_migration_object_out<T*>> wrapped(bVal.name(), wrapper);
            this->out_object(wrapped);
            return;
        }
        T* mptr = bVal.value();
        void* idptr = getVoidPointer<T>(mptr);

        if (this->cut_all_pointers || this->cut_pointers.find(idptr) != this->cut_pointers.end() || (this->cut_shallow_pointers && (bVal.flags() & NVP_SHALLOW)))
            return;

        bool already_stored = false;
        size_t obj_ID = 0;
        size_t ext_ID = 0;
        ChValueSpecific<T> specVal(mptr, bVal.name(), bVal.flags(), bVal.GetCausality(), bVal.GetVariability());
        if (this->external_ptr_id.find(idptr) != this->external_ptr_id.end()) {
            already_stored = true;
            ext_ID = external_ptr_id[idptr];
        }
        if (mptr && this->external_tags.size()) {
            if (specVal.HasGetTag())
                if (this->external_tags.find(specVal.CallGetTag()) != this->external_tags.end()) {
                    already_stored = true;
                    ext_ID = specVal.CallGetTag();
                }
        }
        if (!already_stored) {
            PutPointer(specVal, already_stored, obj_ID);
        }
        PushMigrationOwner(specVal);
        try {
            this->out_ref(specVal, already_stored, obj_ID, ext_ID);
        } catch (...) {
            PopMigrationOwner();
            throw;
        }
        PopMigrationOwner();
    }

    // trick to apply 'virtual out..' on remaining C++ object, that has a function "ArchiveOut"
    template <class T>
    void out_object(ChValueSpecific<T> bVal) {
        bool tracked = false;
        size_t obj_ID = 0;
        if (bVal.flags() & NVP_TRACK_OBJECT) {
            bool already_stored;
            PutPointer(bVal, already_stored, obj_ID);
            if (already_stored) {
                throw std::runtime_error("Cannot serialize tracked object '" + std::string(bVal.name()) + "' by value, AFTER already serialized by pointer.");
            }
            tracked = true;
        }
        PushMigrationOwner(bVal);
        try {
            this->out(bVal, tracked, obj_ID);
        } catch (...) {
            PopMigrationOwner();
            throw;
        }
        PopMigrationOwner();
    }

    template <class T>
    void out(ChValueSpecific<T> bVal) {
        if constexpr (!ChMigrationIsWrapper<T>::value) {
            if (IsMigrationSelection() && (bVal.flags() & NVP_MIGRATION_TRAVERSE)) {
                _wrap_migration_object_out<T> wrapper(bVal, CurrentMigrationOwnerTag(), NextMigrationOrdinal());
                ChValueSpecific<_wrap_migration_object_out<T>> wrapped(bVal.name(), wrapper);
                this->out_object(wrapped);
                return;
            }
        }
        this->out_object(bVal);
    }

    /// Operator to allow easy serialization as myarchive << mydata;
    template <class T>
    ChArchiveOut& operator<<(ChValueSpecific<T> bVal) {
        if (IsMigrationSelection() && !(bVal.flags() & (NVP_MIGRATION | NVP_MIGRATION_TRAVERSE)))
            return *this;
        this->out(bVal);
        return (*this);
    }

    // for backward compatibility
    void VersionWrite(int iv) {
        if (IsMigrationSelection())
            return;
        if (use_versions) {
            this->out(ChValueSpecific<int>("_version", iv));
        }
    }

    template <class T>
    void VersionWrite() {
        if (IsMigrationSelection())
            return;
        if (!use_versions)
            return;
        if (this->cluster_class_versions) {
            if (this->class_versions.find(std::type_index(typeid(T))) == this->class_versions.end()) {
                this->out_version(chrono::class_factory::ChClassVersion<T>::version, std::type_index(typeid(T)));
                this->class_versions[std::type_index(typeid(T))] = chrono::class_factory::ChClassVersion<T>::version;
            }
        } else {
            this->out_version(chrono::class_factory::ChClassVersion<T>::version, std::type_index(typeid(T)));
        }
    }

  protected:
    virtual void out_version(int mver, const std::type_index mtypeid);
};

template <class T>
class _wrap_migration_container_out {
  public:
    _wrap_migration_container_out(ChValueSpecific<T> value, int owner, unsigned int ordinal)
        : value(value), owner(owner), ordinal(ordinal) {}

    void ArchiveOut(ChArchiveOut& archive_out) {
        archive_out.out(ChValueSpecific<int>("_migration_owner", owner));
        archive_out.out(ChValueSpecific<unsigned int>("_migration_member", ordinal));
        archive_out.MigrateContainerOut(value, "_migration_items");
    }

  private:
    ChValueSpecific<T> value;
    int owner;
    unsigned int ordinal;
};

template <class T>
class _wrap_migration_object_out {
  public:
    _wrap_migration_object_out(ChValueSpecific<T> value, int owner, unsigned int ordinal)
        : value(value), owner(owner), ordinal(ordinal) {}

    void ArchiveOut(ChArchiveOut& archive_out) {
        archive_out.out(ChValueSpecific<int>("_migration_owner", owner));
        archive_out.out(ChValueSpecific<unsigned int>("_migration_member", ordinal));
        archive_out.out(ChValueSpecific<int>("_migration_child", ChMigrationGetTag(value.value())));
        archive_out.MigrateTraverseObjectOut(value.value(), "_migration_object");
    }

  private:
    ChValueSpecific<T> value;
    int owner;
    unsigned int ordinal;
};

template <class T>
class _wrap_migration_traversal_out {
  public:
    _wrap_migration_traversal_out(ChValueSpecific<T> value, int owner, unsigned int ordinal)
        : value(value), owner(owner), ordinal(ordinal) {}

    void ArchiveOut(ChArchiveOut& archive_out) {
        archive_out.out(ChValueSpecific<int>("_migration_owner", owner));
        archive_out.out(ChValueSpecific<unsigned int>("_migration_member", ordinal));
        archive_out.MigrateTraversalOut(value, "_migration_items");
    }

  private:
    ChValueSpecific<T> value;
    int owner;
    unsigned int ordinal;
};

template <class T>
class _wrap_migration_traverse_element_out {
  public:
    _wrap_migration_traverse_element_out(T& value) : value(&value) {}

    void ArchiveOut(ChArchiveOut& archive_out) {
        archive_out.out(ChValueSpecific<int>("_migration_child", ChMigrationGetTag(*value)));
        archive_out.MigrateTraverseObjectOut(*value, "_migration_object");
    }

  private:
    T* value;
};

/// Base class for deserializing from archives.
class ChApi ChArchiveIn : public ChArchive {
  protected:
    std::unordered_map<size_t, void*> internal_id_ptr;
    using shared_pair_type = std::pair<std::shared_ptr<void>, std::string>;
    std::unordered_map<void*, shared_pair_type> shared_ptr_map;

    /// container of pointers marker with external IDs to re-bind instead of de-serializing
    std::unordered_map<size_t, void*> external_id_ptr;

    bool can_tolerate_missing_tokens;
    bool try_tolerate_missing_tokens;

    bool on_external_conflict_rebind;
    int  counter_external_conflict_rebind;

    bool migration_mode = false;
    bool migration_payload = false;
    std::vector<ChValue*> migration_owners;
    std::vector<unsigned int> migration_ordinals;

  public:
    ChArchiveIn();

    virtual ~ChArchiveIn() {}

    /// Use the following to declare object IDs that must not be de-serialized
    /// but rather be 'rebind' to already-existing external pointers, given unique IDs.
    /// Note, the IDs can be whatever integer > 0. Use unique IDs per each pointer.
    /// Note, the same IDs must be used when serializing pointers in ArchiveOut.
    /// Note, there is no check on pointer types when rebinding!
    template<typename Ty>
    void RebindExternalPointer(Ty*   mptr, size_t ID) { external_id_ptr[ID] = getVoidPointer<Ty>(mptr); }

    /// Use the following to declare object IDs that must not be de-serialized
    /// but rather be 'rebind' to already-existing external shared pointers, given unique IDs.
    /// Note, the IDs can be whatever integer > 0. Use unique IDs per each pointer.
    /// Note, the same IDs must be used when serializing pointers in ArchiveOut.
    /// Note, there is no casting nor check on types when rebinding, unless true_classname is provided (for registered classes)
    template<typename Ty>
    void RebindExternalPointer(std::shared_ptr<Ty> mptr, size_t ID, std::string true_classname ="") {
        external_id_ptr[ID] = getVoidPointer<Ty>(mptr.get());
        if (true_classname == "")
            shared_ptr_map.emplace(std::make_pair(getVoidPointer<Ty>(mptr.get()), shared_pair_type(mptr, "")));
        else {
            void* ptr_instance = getVoidPointer<Ty>(mptr.get());
            shared_ptr_map.emplace(std::make_pair(ptr_instance, shared_pair_type(std::shared_ptr<void>(mptr,ptr_instance), true_classname)));
        }
    }

    /// Access the map of pointer(s) that must not be de-serialized
    /// but rather re-bind from unique IDs. Suggested: manipulate via RebindExternalPointer.
    std::unordered_map<size_t, void*>& ExternalPointersMap() { return external_id_ptr; }

    /// Access the map of shared_pointer(s) used when re-binding pointers.
    /// Automatically managed, no need to manipulate except for debug or optimizations.
    std::unordered_map<void*, shared_pair_type>& SharedPointersMap() { return shared_ptr_map; }

    /// Assume one deserialize a ptr to an object whose object ID is corresponding to an ID that is 
    /// in already the external_id_ptr. If this SetOnExternalConflictRebind(true), as default, then the 
    /// deserialized object is deleted and ptr will point to the already existing object in external_id_ptr.
    /// Otherwise if SetOnExternalConflictRebind(false), the object will be created as usual (at the risk of having n objects with same tag).
    void SetOnExternalConflictRebind(bool mset) { this->on_external_conflict_rebind = mset; }
    
    /// Returns n. of times that an event of on_external_conflict_rebind type has happened, for profiling/debugging
    int GetCounterExternalConflictRebind() {  return this->counter_external_conflict_rebind; }

    /// Returns true if the class can tolerate missing tokes;
    /// on the contrary the archive must contain a complete set of info about the object that is going to be loaded
    bool CanTolerateMissingTokens() const { return can_tolerate_missing_tokens; }

    /// Suggest the archive to tolerate missing tokens/properties in the archive file;
    /// The function returns the new settings: for those classes for which CanTolerateMissingTokens returns false
    /// this function does not have any effect and will trivially return false.
    virtual bool TryTolerateMissingTokens(bool) { return try_tolerate_missing_tokens; }

    /// Returns true if the archive is currently tolerating missing tokens.
    bool GetTolerateMissingTokens() const { return try_tolerate_missing_tokens; }

    bool IsMigration() const { return migration_mode; }
    bool IsMigrationSelection() const { return migration_mode && !migration_payload; }

    template <class T>
    void MigrateIn(T& root, const std::string& name = "root") {
        const bool old_mode = migration_mode;
        const bool old_payload = migration_payload;
        migration_mode = true;
        migration_payload = false;
        try {
            ChValueSpecific<T> root_value(name, root);
            this->in(root_value);
        } catch (...) {
            migration_mode = old_mode;
            migration_payload = old_payload;
            throw;
        }
        migration_mode = old_mode;
        migration_payload = old_payload;
    }

  protected:
    void PushMigrationOwner(ChValue& value) {
        migration_owners.push_back(&value);
        migration_ordinals.push_back(0);
    }

    void PopMigrationOwner() {
        migration_owners.pop_back();
        migration_ordinals.pop_back();
    }

    int CurrentMigrationOwnerTag() const {
        if (migration_owners.empty() || !migration_owners.back()->HasGetTag())
            return 0;
        return migration_owners.back()->CallGetTag();
    }

    unsigned int NextMigrationOrdinal() {
        if (migration_ordinals.empty())
            return 0;
        return ++migration_ordinals.back();
    }

  public:
    /// Find a pointer in pointer map: eventually add it to map if it
    /// was not previously inserted. Returns already_stored=false if was
    /// already inserted. Return 'obj_ID' offset in vector in any case.
    /// For null pointers, always return 'already_stored'=true, and 'obj_ID'=0.
    void PutNewPointer(void* object, size_t obj_ID) {
        if (internal_id_ptr.find(obj_ID) != internal_id_ptr.end())
            throw std::runtime_error("Expected to create a new object from pointer, but was already created.");

        internal_id_ptr[obj_ID] = object;
    }

  public:
    //---------------------------------------------------
    // INTERFACES - to be implemented by children classes
    //

    // for integral types:
    virtual bool in(ChValueSpecific<bool> bVal) = 0;
    virtual bool in(ChValueSpecific<int> bVal) = 0;
    virtual bool in(ChValueSpecific<double> bVal) = 0;
    virtual bool in(ChValueSpecific<float> bVal) = 0;
    virtual bool in(ChValueSpecific<char> bVal) = 0;
    virtual bool in(ChValueSpecific<unsigned int> bVal) = 0;
    virtual bool in(ChValueSpecific<std::string> bVal) = 0;
    virtual bool in(ChValueSpecific<unsigned long> bVal) = 0;
    virtual bool in(ChValueSpecific<unsigned long long> bVal) = 0;
    virtual bool in(ChValueSpecific<ChEnumMapperBase> bVal) = 0;

    // for custom C++ objects - see 'wrapping' trick below
    virtual bool in(ChValueSpecific<ChFunctorArchiveIn> bVal) = 0;

    // for pointed objects (return pointer of created object if new allocation, if reused just return null)
    virtual bool in_ref(ChValueSpecific<ChFunctorArchiveIn> bVal, void** ptr, std::string& true_classname) = 0;

    // for wrapping arrays and lists
    virtual bool in_array_pre(const std::string& name, size_t& msize) = 0;
    virtual void in_array_between(const std::string& name) = 0;
    virtual void in_array_end(const std::string& name) = 0;

    template <class T>
    void RegisterMigrationExternal(T& element) {
        using ValueType = typename ChMigrationPointee<T>::type;
        if constexpr (ChDetect_GetTag<ValueType>::value) {
            const int tag = ChMigrationGetTag(element);
            if (tag <= 0)
                return;
            if constexpr (ChMigrationIsSharedPtr<T>::value) {
                ChValueSpecific<ValueType> spec(element.get(), "external");
                this->RebindExternalPointer(element, static_cast<size_t>(tag), spec.GetClassRegisteredName());
            } else if constexpr (std::is_pointer<T>::value) {
                this->RebindExternalPointer(element, static_cast<size_t>(tag));
            } else {
                this->RebindExternalPointer(&element, static_cast<size_t>(tag));
            }
        }
    }

    template <class T>
    bool SameMigrationIdentity(const T& left, const T& right) const {
        using ValueType = typename ChMigrationPointee<T>::type;
        if constexpr (std::is_pointer<T>::value || ChMigrationIsSharedPtr<T>::value) {
            if (left == right)
                return true;
        }
        if constexpr (ChDetect_GetTag<ValueType>::value) {
            const int left_tag = ChMigrationGetTag(const_cast<T&>(left));
            const int right_tag = ChMigrationGetTag(const_cast<T&>(right));
            return left_tag > 0 && left_tag == right_tag;
        } else {
            return false;
        }
    }

    template <class Container>
    void MigrateContainerIn(ChValueSpecific<Container> bVal, const std::string& array_name) {
        for (auto& element : bVal.value())
            RegisterMigrationExternal(element);
        ChValueSpecific<Container> array_value(array_name, bVal.value(), bVal.flags());
        size_t array_size = 0;
        if (!this->in_array_pre(array_name, array_size))
            return;
        for (size_t index = 0; index < array_size; ++index) {
            typename Container::value_type element{};
            ChValueSpecific<typename Container::value_type> array_element(std::to_string(index), element);
            migration_payload = true;
            try {
                this->in(array_element);
            } catch (...) {
                migration_payload = false;
                throw;
            }
            migration_payload = false;
            bool duplicate = false;
            for (auto& existing : bVal.value()) {
                if (SameMigrationIdentity(existing, element)) {
                    duplicate = true;
                    break;
                }
            }
            if (!duplicate) {
                auto callback = bVal.GetMigrationCallback();
                if (callback)
                    callback(std::move(element));
                else
                    bVal.value().push_back(std::move(element));
            }
            this->in_array_between(array_name);
        }
        this->in_array_end(array_name);
    }

    template <class T>
    void MigrateTraverseObjectIn(T& value, const std::string& name) {
        using ValueType = typename ChMigrationPointee<T>::type;
        ChValueSpecific<ValueType> object_value(name, ChMigrationPointee<T>::Get(value));
        this->in_object(object_value);
    }

    template <class Container>
    void MigrateTraverseTaggedElementIn(Container& container, int tag, const std::string& name) {
        for (auto& element : container) {
            if (ChMigrationGetTag(element) == tag) {
                MigrateTraverseObjectIn(element, name);
                return;
            }
        }
        throw std::runtime_error("Migration cannot find traversal container with tag " + std::to_string(tag) + ".");
    }

    template <class Container>
    void MigrateTraversalIn(ChValueSpecific<Container> bVal, const std::string& array_name) {
        size_t array_size = 0;
        if (!this->in_array_pre(array_name, array_size))
            return;
        for (size_t index = 0; index < array_size; ++index) {
            _wrap_migration_traverse_element_in<Container> wrapper(bVal.value());
            ChValueSpecific<_wrap_migration_traverse_element_in<Container>> wrapped(std::to_string(index), wrapper);
            this->in_object(wrapped);
            this->in_array_between(array_name);
        }
        this->in_array_end(array_name);
    }

    //---------------------------------------------------

    // trick to wrap enum mappers:
    template <class T>
    bool in(ChValueSpecific<ChEnumMapper<T>> bVal) {
        ChValueSpecific<ChEnumMapperBase> tmpnv(bVal.name(), bVal.value(), bVal.flags(), bVal.GetCausality(),
                                            bVal.GetVariability());
        return this->in(tmpnv);
    }

    // trick to wrap C++ fixed-size arrays:
    template <class T, size_t N>
    bool in(ChValueSpecific<T[N]> bVal) {
        size_t arraysize;
        if (!this->in_array_pre(bVal.name(), arraysize))
            return false;
        if (arraysize != sizeof(bVal.value()) / sizeof(T)) {
            throw std::runtime_error("Size of [] saved array does not match size of receiver array " +
                                     std::string(bVal.name()) + ".");
        }
        for (size_t i = 0; i < arraysize; ++i) {
            T element;
            ChValueSpecific<T> array_val(std::to_string(i), element);
            this->in(array_val);
            bVal.value()[i] = element;
            this->in_array_between(bVal.name());
        }
        this->in_array_end(bVal.name());
        return true;
    }

    // trick to wrap std::vector container
    template <class T>
    bool in(ChValueSpecific<std::vector<T>> bVal) {
        if (IsMigrationSelection() && (bVal.flags() & NVP_MIGRATION)) {
            _wrap_migration_container_in<std::vector<T>> wrapper(bVal, CurrentMigrationOwnerTag(), NextMigrationOrdinal());
            ChValueSpecific<_wrap_migration_container_in<std::vector<T>>> wrapped(bVal.name(), wrapper);
            this->in_object(wrapped);
            return true;
        }
        if (IsMigrationSelection() && (bVal.flags() & NVP_MIGRATION_TRAVERSE)) {
            _wrap_migration_traversal_in<std::vector<T>> wrapper(bVal, CurrentMigrationOwnerTag(), NextMigrationOrdinal());
            ChValueSpecific<_wrap_migration_traversal_in<std::vector<T>>> wrapped(bVal.name(), wrapper);
            this->in_object(wrapped);
            return true;
        }
        bVal.value().clear();
        size_t arraysize;
        if (!this->in_array_pre(bVal.name(), arraysize))  // TODO: DARIOM check why it was commented out
            return false;
        bVal.value().resize(arraysize);
        for (size_t i = 0; i < arraysize; ++i) {
            T element;
            ChValueSpecific<T> array_val(std::to_string(i), element);
            this->in(array_val);
            bVal.value()[i] = element;
            this->in_array_between(bVal.name());
        }
        this->in_array_end(bVal.name());
        return true;
    }

    // trick to wrap std::list container
    template <class T>
    bool in(ChValueSpecific<std::list<T>> bVal) {
        if (IsMigrationSelection() && (bVal.flags() & NVP_MIGRATION)) {
            _wrap_migration_container_in<std::list<T>> wrapper(bVal, CurrentMigrationOwnerTag(), NextMigrationOrdinal());
            ChValueSpecific<_wrap_migration_container_in<std::list<T>>> wrapped(bVal.name(), wrapper);
            this->in_object(wrapped);
            return true;
        }
        if (IsMigrationSelection() && (bVal.flags() & NVP_MIGRATION_TRAVERSE)) {
            _wrap_migration_traversal_in<std::list<T>> wrapper(bVal, CurrentMigrationOwnerTag(), NextMigrationOrdinal());
            ChValueSpecific<_wrap_migration_traversal_in<std::list<T>>> wrapped(bVal.name(), wrapper);
            this->in_object(wrapped);
            return true;
        }
        bVal.value().clear();
        size_t arraysize;
        if (!this->in_array_pre(bVal.name(), arraysize))
            return false;
        for (size_t i = 0; i < arraysize; ++i) {
            T element;
            ChValueSpecific<T> array_val(std::to_string(i), element);
            this->in(array_val);
            bVal.value().push_back(element);
            this->in_array_between(bVal.name());
        }
        this->in_array_end(bVal.name());
        return true;
    }

    // trick to wrap std::pair container
    template <class T, class Tv>
    bool in(ChValueSpecific<std::pair<T, Tv>> bVal) {
        _wrap_pair<T, Tv> mpair(bVal.value());
        ChValueSpecific<_wrap_pair<T, Tv>> pair_val(bVal.name(), mpair);
        return this->in(pair_val);
    }

    // trick to wrap std::complex container
    template <class T>
    bool in(ChValueSpecific<std::complex<T>> bVal) {
        _wrap_complex<T> cplx(bVal.value());
        ChValueSpecific<_wrap_complex<T>> cplx_val(bVal.name(), cplx);
        return this->in(cplx_val);
    }

    // trick to wrap std::unordered_map container
    template <class T, class Tv>
    bool in(ChValueSpecific<std::unordered_map<T, Tv>> bVal) {
        bVal.value().clear();
        size_t arraysize;
        if (!this->in_array_pre(bVal.name(), arraysize))
            return false;
        for (size_t i = 0; i < arraysize; ++i) {
            std::pair<T, Tv> mpair;
            ChValueSpecific<std::pair<T, Tv>> array_val(std::to_string(i), mpair);
            this->in(array_val);
            // store in map; constant time:
            bVal.value()[mpair.first] = mpair.second;
            this->in_array_between(bVal.name());
        }
        this->in_array_end(bVal.name());
        return true;
    }

    // trick to wrap std::unordered_set container
    template <class T>
    bool in(ChValueSpecific<std::unordered_set<T>> bVal) {
        bVal.value().clear();
        size_t arraysize;
        if (!this->in_array_pre(bVal.name(), arraysize))
            return false;
        for (size_t i = 0; i < arraysize; ++i) {
            T melement;
            ChValueSpecific<T> array_val(std::to_string(i), melement);
            this->in(array_val);
            // store in map; constant time:
            bVal.value().insert(melement);
            this->in_array_between(bVal.name());
        }
        this->in_array_end(bVal.name());
        return true;
    }

    // trick to wrap std::map container
    template <class T, class Tv>
    bool in(ChValueSpecific<std::map<T, Tv>> bVal) {
        bVal.value().clear();
        size_t arraysize;
        if (!this->in_array_pre(bVal.name(), arraysize))
            return false;
        for (size_t i = 0; i < arraysize; ++i) {
            std::pair<T, Tv> mpair;
            ChValueSpecific<std::pair<T, Tv>> array_val(std::to_string(i), mpair);
            this->in(array_val);
            // store in map; constant time:
            bVal.value()[mpair.first] = mpair.second;
            this->in_array_between(bVal.name());
        }
        this->in_array_end(bVal.name());
        return true;
    }

    // trick to call in_ref on ChSharedPointer:
    template <class T>
    bool in(ChValueSpecific<std::shared_ptr<T>> bVal) {
        if (IsMigrationSelection() && (bVal.flags() & NVP_MIGRATION_TRAVERSE)) {
            _wrap_migration_object_in<std::shared_ptr<T>> wrapper(bVal, CurrentMigrationOwnerTag(), NextMigrationOrdinal());
            ChValueSpecific<_wrap_migration_object_in<std::shared_ptr<T>>> wrapped(bVal.name(), wrapper);
            this->in_object(wrapped);
            return true;
        }
        T* mptr;
        ChFunctorArchiveInSpecificPtr<T> specFuncA(&mptr);
        ChValueSpecific<ChFunctorArchiveIn> mtmp(bVal.name(), specFuncA, bVal.flags(), bVal.GetCausality(),
                                             bVal.GetVariability());
        void* newptr;
        std::string true_classname;
        bool success = this->in_ref(mtmp, &newptr, true_classname);

        if (!success)
            return false;

        // 'mtmp' might contain a pointer to:
        // I) an object of type T
        // II) an object of type derived from T
        // III) null
        // (see ChArchiveJSON::in_ref for further details)

        // III) Get rid of nullptr immediately; no need to update shared_ptr_map
        if (!mptr) {
            bVal.value() = std::shared_ptr<T>(nullptr);
            return true;
        }

        // bVal must now be updated (in_ref just modified mtmp!)
        // Some additional complication respect to raw pointers:
        // it must properly increment shared count of shared pointers.
        void* idptr = getVoidPointer<T>(mptr);
        std::unordered_map<void*, shared_pair_type>::iterator existing_sh_ptr = shared_ptr_map.find(idptr);
        if (newptr || existing_sh_ptr == shared_ptr_map.end()) {
            // CASE A: newly created object or object created through raw pointers.
            //   mptr (== *mtmp._value.pt2Object) has already been properly converted to type T
            // no matter if case I) or case II)
            bVal.value() = std::shared_ptr<T>(mptr);
            // shared_ptr_map, on the contrary, needs to know the *true* address of the referred object
            // i.e. the address of the most derived type, so use an 'aliasing constructor' of shared_ptr using the most derived idptr,
            // then holds a copy of a shared_prt so to be able to add to it if anyone else is going to refer to it
            shared_ptr_map.emplace(
                std::make_pair(idptr, std::make_pair(std::shared_ptr<void>(bVal.value(),idptr), true_classname)));
        } else {
            // case B: existing object already referenced by a shared_ptr, so increment ref count
            std::shared_ptr<void> converted_shptr =
                ChCastingMap::Convert(existing_sh_ptr->second.second, std::type_index(typeid(bVal.value().get())),
                                      existing_sh_ptr->second.first);  // TODO: DARIOM compact
            bVal.value() = std::static_pointer_cast<T>(converted_shptr);
        }

        return true;
    }

    // trick to call in_ref on raw pointers:
    template <class T>
    bool in(ChValueSpecific<T*> bVal) {
        if (IsMigrationSelection() && (bVal.flags() & NVP_MIGRATION_TRAVERSE)) {
            _wrap_migration_object_in<T*> wrapper(bVal, CurrentMigrationOwnerTag(), NextMigrationOrdinal());
            ChValueSpecific<_wrap_migration_object_in<T*>> wrapped(bVal.name(), wrapper);
            this->in_object(wrapped);
            return true;
        }
        ChFunctorArchiveInSpecificPtr<T> specFuncA(&bVal.value());
        void* newptr;
        std::string true_classname;
        return this->in_ref(ChValueSpecific<ChFunctorArchiveIn>(bVal.name(), specFuncA, bVal.flags(), bVal.GetCausality(),
                                                            bVal.GetVariability()),
                            &newptr, true_classname);
    }

    // trick to apply 'virtual in..' on C++ objects that has a function "ArchiveIn":
    template <class T>
    bool in_object(ChValueSpecific<T> bVal) {
        ChFunctorArchiveInSpecific<T> specFuncA(&bVal.value());
        PushMigrationOwner(bVal);
        bool result = false;
        try {
            result = this->in(ChValueSpecific<ChFunctorArchiveIn>(bVal.name(), specFuncA, bVal.flags(), bVal.GetCausality(),
                                                                bVal.GetVariability()));
        } catch (...) {
            PopMigrationOwner();
            throw;
        }
        PopMigrationOwner();
        return result;
    }

    template <class T>
    bool in(ChValueSpecific<T> bVal) {
        if (IsMigrationSelection() && (bVal.flags() & NVP_MIGRATION_TRAVERSE)) {
            _wrap_migration_object_in<T> wrapper(bVal, CurrentMigrationOwnerTag(), NextMigrationOrdinal());
            ChValueSpecific<_wrap_migration_object_in<T>> wrapped(bVal.name(), wrapper);
            this->in_object(wrapped);
            return true;
        }
        return this->in_object(bVal);
    }

    /// Operator to allow easy serialization as   myarchive << mydata;

    template <class T>
    ChArchiveIn& operator>>(ChValueSpecific<T> bVal) {
        if (IsMigrationSelection() && !(bVal.flags() & (NVP_MIGRATION | NVP_MIGRATION_TRAVERSE)))
            return *this;
        this->in(bVal);
        return (*this);
    }

    // For backward compatibility
    int VersionRead() {
        if (IsMigrationSelection())
            return 99999;
        if (use_versions) {
            int mver = 99999;
            if (!this->in(ChValueSpecific<int>("_version", mver)))
                return 99999;
            return mver;
        }
        return 99999;
    }

    template <class T>
    int VersionRead() {
        if (IsMigrationSelection())
            return 99999;
        if (!use_versions)
            return 99999;
        if (this->cluster_class_versions) {
            auto version = this->class_versions.find(std::type_index(typeid(T)));
            if (version != this->class_versions.end())
                return version->second;
            int iv = this->in_version(typeid(T));
            this->class_versions[std::type_index(typeid(T))] = iv;
            return iv;
        }
        return this->in_version(typeid(T));
    }

  protected:
    virtual int in_version(const std::type_index mtypeid);
};

template <class T>
class _wrap_migration_container_in {
  public:
    _wrap_migration_container_in(ChValueSpecific<T> value, int owner, unsigned int ordinal)
        : value(value), owner(owner), ordinal(ordinal) {}

    void ArchiveIn(ChArchiveIn& archive_in) {
        int actual_owner = 0;
        unsigned int actual_ordinal = 0;
        if (!archive_in.in(ChValueSpecific<int>("_migration_owner", actual_owner)) ||
            !archive_in.in(ChValueSpecific<unsigned int>("_migration_member", actual_ordinal)))
            throw std::runtime_error("Incomplete migration container envelope.");
        if (actual_owner != owner || actual_ordinal != ordinal)
            throw std::runtime_error("Migration container route mismatch.");
        archive_in.MigrateContainerIn(value, "_migration_items");
    }

  private:
    ChValueSpecific<T> value;
    int owner;
    unsigned int ordinal;
};

template <class T>
class _wrap_migration_object_in {
  public:
    _wrap_migration_object_in(ChValueSpecific<T> value, int owner, unsigned int ordinal)
        : value(value), owner(owner), ordinal(ordinal) {}

    void ArchiveIn(ChArchiveIn& archive_in) {
        int actual_owner = 0;
        int child = 0;
        unsigned int actual_ordinal = 0;
        if (!archive_in.in(ChValueSpecific<int>("_migration_owner", actual_owner)) ||
            !archive_in.in(ChValueSpecific<unsigned int>("_migration_member", actual_ordinal)) ||
            !archive_in.in(ChValueSpecific<int>("_migration_child", child)))
            throw std::runtime_error("Incomplete migration traversal envelope.");
        if (actual_owner != owner || actual_ordinal != ordinal || child != ChMigrationGetTag(value.value()))
            throw std::runtime_error("Migration traversal route mismatch.");
        archive_in.MigrateTraverseObjectIn(value.value(), "_migration_object");
    }

  private:
    ChValueSpecific<T> value;
    int owner;
    unsigned int ordinal;
};

template <class T>
class _wrap_migration_traversal_in {
  public:
    _wrap_migration_traversal_in(ChValueSpecific<T> value, int owner, unsigned int ordinal)
        : value(value), owner(owner), ordinal(ordinal) {}

    void ArchiveIn(ChArchiveIn& archive_in) {
        int actual_owner = 0;
        unsigned int actual_ordinal = 0;
        if (!archive_in.in(ChValueSpecific<int>("_migration_owner", actual_owner)) ||
            !archive_in.in(ChValueSpecific<unsigned int>("_migration_member", actual_ordinal)))
            throw std::runtime_error("Incomplete migration traversal envelope.");
        if (actual_owner != owner || actual_ordinal != ordinal)
            throw std::runtime_error("Migration traversal route mismatch.");
        archive_in.MigrateTraversalIn(value, "_migration_items");
    }

  private:
    ChValueSpecific<T> value;
    int owner;
    unsigned int ordinal;
};

template <class Container>
class _wrap_migration_traverse_element_in {
  public:
    _wrap_migration_traverse_element_in(Container& container) : container(&container) {}

    void ArchiveIn(ChArchiveIn& archive_in) {
        int child = 0;
        if (!archive_in.in(ChValueSpecific<int>("_migration_child", child)))
            throw std::runtime_error("Missing migration traversal child tag.");
        archive_in.MigrateTraverseTaggedElementIn(*container, child, "_migration_object");
    }

  private:
    Container* container;
};

template <class TClass>
void ChValueSpecific<TClass>::CallOut(ChArchiveOut& archive_out) {
    archive_out.out(*this);
}

/// @} chrono_serialization

}  // end namespace chrono

#endif
