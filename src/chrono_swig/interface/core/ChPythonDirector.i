// Keep the Python object behind a SWIG director alive while C++ holds it.
//
// A Python class derived from a director class is a C++ director object plus its Python peer, which
// owns the overrides and is only borrowed by SWIG. A shared_ptr passed to C++ keeps the director alive
// but not the peer, so C++ would call into a freed Python object once Python drops its last reference.
//
// %ChKeepPythonDirector(TYPE) applies to every std::shared_ptr<TYPE> argument wrapped after it: when the
// argument is a director, the shared_ptr handed to C++ also owns one reference to the Python peer,
// released with the GIL held when the last C++ owner goes away. Apply it, in the .i file that wraps
// TYPE, to each director base class that C++ stores through a shared_ptr. Python only; for other
// target languages the macro expands to nothing.

#ifndef CH_PYTHON_DIRECTOR_I
#define CH_PYTHON_DIRECTOR_I

#ifdef SWIGPYTHON

%fragment("ChKeepPythonDirector", "header") {
    struct ChPythonDirectorOwner {
        std::shared_ptr<void> object;
        void operator()(PyObject* peer) const {
            auto gil = PyGILState_Ensure();
            Py_DECREF(peer);
            PyGILState_Release(gil);
        }
    };
    template <class T>
    static std::shared_ptr<T> ChKeepPythonDirector(const std::shared_ptr<T>& object) {
        auto director = dynamic_cast<Swig::Director*>(object.get());
        if (!director || std::get_deleter<ChPythonDirectorOwner>(object))
            return object;
        auto peer = director->swig_get_self();
        Py_INCREF(peer);
        std::shared_ptr<PyObject> owner(peer, ChPythonDirectorOwner{object});
        return std::shared_ptr<T>(owner, object.get());
    }
}

%define %ChKeepPythonDirector(TYPE)
%typemap(check, fragment="ChKeepPythonDirector") std::shared_ptr<TYPE> {
    $1 = ChKeepPythonDirector($1);
}
%typemap(check, fragment="ChKeepPythonDirector") const std::shared_ptr<TYPE>&
    (std::shared_ptr<TYPE> pinned) {
    pinned = ChKeepPythonDirector(*$1);
    $1 = &pinned;
}
%enddef

#else

%define %ChKeepPythonDirector(TYPE)
%enddef

#endif

#endif
