#include "chrono/serialization/ChArchiveBinary.h"

namespace chrono {

ChArchiveOutBinary::ChArchiveOutBinary(std::ostream& stream_out) : m_ostream(stream_out) {}

ChArchiveOutBinary::~ChArchiveOutBinary() {}

void ChArchiveOutBinary::out(ChValueSpecific<unsigned int> bVal) {
    write(bVal.value());
}

void ChArchiveOutBinary::out(ChValueSpecific<char> bVal) {
    write(bVal.value());
}

void ChArchiveOutBinary::out(ChValueSpecific<float> bVal) {
    write(bVal.value());
}

void ChArchiveOutBinary::out(ChValueSpecific<double> bVal) {
    write(bVal.value());
}

void ChArchiveOutBinary::out(ChValueSpecific<int> bVal) {
    write(bVal.value());
}

void ChArchiveOutBinary::out(ChValueSpecific<bool> bVal) {
    write(bVal.value());
}

void ChArchiveOutBinary::out(ChValueSpecific<unsigned long> bVal) {
    write(bVal.value());
}

void ChArchiveOutBinary::out(ChValueSpecific<unsigned long long> bVal) {
    write(bVal.value());
}

void ChArchiveOutBinary::out(ChValueSpecific<ChEnumMapperBase> bVal) {
    int int_val = bVal.value().GetValueAsInt();
    write(int_val);
}

void ChArchiveOutBinary::out(ChValueSpecific<const char*> bVal) {
    write(bVal.value());
}

void ChArchiveOutBinary::out(ChValueSpecific<std::string> bVal) {
    write(bVal.value());
}

void ChArchiveOutBinary::out_array_pre(ChValue& bVal, size_t size) {
    write(size);
}

void ChArchiveOutBinary::out_array_between(ChValue& bVal, size_t size) {}

void ChArchiveOutBinary::out_array_end(ChValue& bVal, size_t size) {}

// for custom c++ objects:

void ChArchiveOutBinary::out(ChValue& bVal, bool tracked, size_t obj_ID) {
    if (tracked) {
        write("typ");
        write(bVal.GetClassRegisteredName());

        write("oID");
        write(obj_ID);
    }
    bVal.CallArchiveOut(*this);
}

void ChArchiveOutBinary::out_ref(ChValue& bVal, bool already_inserted, size_t obj_ID, size_t ext_ID) {
    std::string classname = bVal.GetClassRegisteredName();
    if (classname.length() > 0) {
        write("typ");
        write(classname);
    }

    if (!already_inserted) {
        // new object, we have to full serialize it
        write("oID");   // serialize 'this was already saved' info as "oID" string
        write(obj_ID);  // serialize obj_ID in pointers vector as ID
        bVal.CallArchiveOutConstructor(*this);
        bVal.CallArchiveOut(*this);
    } else {
        if (obj_ID || bVal.IsNull()) {
            // Object already in list. Only store obj_ID as ID
            write("rID");   // serialize 'this was already saved' info as "rID" string
            write(obj_ID);  // serialize obj_ID in pointers vector as ID
        }
        if (ext_ID) {
            // Object is external. Only store ref_ID as ID
            write("eID");   // serialize info as "eID" string
            write(ext_ID);  // serialize ext_ID in pointers vector as ID
        }
    }
}

template <>
std::ostream& ChArchiveOutBinary::write(std::string val) {
    // both std::string and char* variables will have the same footprint in the binary file
    // i.e. [length, not considering null-terminator][sequence of chars, without null termination]
    // In this way a char* can load a sequence originally written by an std::string and the other way around
    return write(val.c_str());
}

template <>
std::ostream& ChArchiveOutBinary::write(bool val) {
    // expanded to the size of a char for consistency
    char bool_val = static_cast<char>(val);
    return m_ostream.write(&bool_val, 1);
}

template <>
std::ostream& ChArchiveOutBinary::write(const char* val) {
    // the null termination won't be written on file, nor counted as length
    size_t str_len = strlen(val);
    write(str_len);
    return m_ostream.write(val, str_len);
}

// for wrapping arrays and lists
ChArchiveInBinary::ChArchiveInBinary(std::istream& stream_in) : m_istream(stream_in) {
    can_tolerate_missing_tokens = false;

    union {
        int word;
        unsigned char byte;
    } endian_test;

    endian_test.word = 1;
    m_big_endian_machine = (endian_test.byte != 1 ? true : false);
}

ChArchiveInBinary::~ChArchiveInBinary() {}

bool ChArchiveInBinary::in(ChValueSpecific<unsigned int> bVal) {
    read(bVal.value());
    return true;
}

bool ChArchiveInBinary::in(ChValueSpecific<char> bVal) {
    read(bVal.value());
    return true;
}

bool ChArchiveInBinary::in(ChValueSpecific<float> bVal) {
    read(bVal.value());
    return true;
}

bool ChArchiveInBinary::in(ChValueSpecific<double> bVal) {
    read(bVal.value());
    return true;
}

////Can they merged in just one instance?

bool ChArchiveInBinary::in(ChValueSpecific<int> bVal) {
    read(bVal.value());
    return true;
}

bool ChArchiveInBinary::in(ChValueSpecific<bool> bVal) {
    char bool_char;
    m_istream.read(&bool_char, sizeof(char));
    bVal.value() = static_cast<bool>(bool_char);
    return true;
}

bool ChArchiveInBinary::in(ChValueSpecific<unsigned long> bVal) {
    read(bVal.value());
    return true;
}

bool ChArchiveInBinary::in(ChValueSpecific<unsigned long long> bVal) {
    read(bVal.value());
    return true;
}

bool ChArchiveInBinary::in_array_pre(const std::string& name, size_t& size) {
    read(size);
    return true;
}

bool ChArchiveInBinary::in_ref(ChValueSpecific<ChFunctorArchiveIn> bVal, void** ptr, std::string& true_classname) {
    void* new_ptr = nullptr;

    std::string entry;
    read(entry);

    if (entry == "typ") {
        read(true_classname);
        read(entry);
    }

    // TODO: DARIOM check when things are not found like in JSON and XML

    if (entry == "rID") {
        size_t ref_ID = 0;
        //  Was a shared object: just get the pointer to already-retrieved
        read(ref_ID);

        // First check internal_id_ptr (objects created during this deserialization)
        if (this->internal_id_ptr.find(ref_ID) != this->internal_id_ptr.end()) {
            bVal.value().SetRawPtr(ChCastingMap::Convert(true_classname, bVal.value().GetObjectPtrTypeindex(), internal_id_ptr[ref_ID]));
        }
        // Fallback to external_id_ptr (pre-existing objects registered before deserialization)
        else if (this->external_id_ptr.find(ref_ID) != this->external_id_ptr.end()) {
            bVal.value().SetRawPtr(ChCastingMap::Convert(true_classname, bVal.value().GetObjectPtrTypeindex(), external_id_ptr[ref_ID]));
        } else {
            throw std::runtime_error("In object '" + std::string(bVal.name()) + "' the reference ID " + std::to_string((int)ref_ID) + " is not a valid number.");
        }

    } else if (entry == "eID") {
        size_t ext_ID = 0;
        // Was an external object: just get the pointer to external
        read(ext_ID);

        if (this->external_id_ptr.find(ext_ID) == this->external_id_ptr.end())
            throw std::runtime_error("In object '" + std::string(bVal.name()) + "' the external reference ID " +
                                     std::to_string((int)ext_ID) + " cannot be rebuilt.");

        bVal.value().SetRawPtr(
            ChCastingMap::Convert(true_classname, bVal.value().GetObjectPtrTypeindex(), external_id_ptr[ext_ID]));
    } else if (entry == "oID") {
        size_t obj_ID = 0;
        read(obj_ID);

        // see ChArchiveJSON for further details
        bVal.value().CallConstructor(*this, true_classname);

        new_ptr = bVal.value().GetRawPtr();

        // Unlikely, but might happen: one serialized an object (full, not as reference), but was already in
        // external_id_ptr, so we have to rebind the pointer to the already existing object, and delete
        // the new one just created now when deserializing:
        if (this->on_external_conflict_rebind && (this->external_id_ptr.find(obj_ID) != this->external_id_ptr.end())) {
            // consume input serialized data anyway to keep the file scanning in sync
            bVal.value().CallArchiveIn(*this, true_classname);
            // delete the new object 
            bVal.value().CallDestructor();
            // return info that no obj is created
            new_ptr = 0;
            // force to point to the already existin obj contained in  external_id_ptr 
            bVal.value().SetRawPtr(ChCastingMap::Convert(true_classname, bVal.value().GetObjectPtrTypeindex(), external_id_ptr[obj_ID]));
            // for profiling
            ++counter_external_conflict_rebind;
        }

        if (new_ptr) {
            PutNewPointer(new_ptr, obj_ID);
            // 3) Deserialize
            bVal.value().CallArchiveIn(*this, true_classname);
        } else if (!bVal.value().GetRawPtr()) {
            throw std::runtime_error("Archive cannot create object" + true_classname);
        }

    }

    ////TODO: DARIOM check if it is needed
    ////else
    ////    bVal.value().SetRawPtr(nullptr);

    *ptr = new_ptr;
    return true;
}

//  for custom c++ objects:
bool ChArchiveInBinary::in(ChValueSpecific<ChFunctorArchiveIn> bVal) {
    if (bVal.flags() & NVP_TRACK_OBJECT) {
        std::string entry;
        size_t obj_ID = 0;

        // TODO: DARIOM check if it works this way
        read(entry);
        if (entry == "typ") {
            read(entry);
            read(entry);
        }
        if (entry == "oID") {
            read(obj_ID);
        }

        PutNewPointer(bVal.value().GetRawPtr(), obj_ID);
    }
    bVal.value().CallArchiveIn(*this);
    return true;
}

bool ChArchiveInBinary::in(ChValueSpecific<ChEnumMapperBase> bVal) {
    int foo;
    read(foo);
    bVal.value().SetValueAsInt(foo);
    return true;
}

bool ChArchiveInBinary::in(ChValueSpecific<std::string> bVal) {
    read(bVal.value());
    return true;
}

template <>
std::istream& ChArchiveInBinary::read(std::string& val) {
    val = "";
    size_t str_len = 0;
    read(str_len);
    val.resize(str_len);
    return m_istream.read(&val[0], str_len);
}

template <>
std::istream& ChArchiveInBinary::read(bool& val) {
    char bool_val;
    m_istream.read(&bool_val, 1);
    val = static_cast<bool>(bool_val);
    return m_istream;
}

template <>
std::istream& ChArchiveInBinary::read(char*& val) {
    int str_len = 0;
    read(str_len);
    return m_istream.read(val, str_len);
}

}  // end namespace chrono