%{

/* Includes the header in the wrapper code */
#include <math.h>  
#include "chrono/core/ChMatrix.h"
#include <Eigen/Core>
#include <Eigen/Dense>

#include "Eigen/src/Core/Matrix.h"
#include "Eigen/src/Core/util/Macros.h"

using namespace chrono;


#ifdef CHRONO_PYTHON_NUMPY
#include <numpy/arrayobject.h>
#endif
%}

#ifdef SWIGPYTHON  // --------------------------------------------------------------------- PYTHON

/*
typemaps redefine inputs and outputs of the methods that have the same arguments NAME and TYPE such as  (double* p, int len)

typemap in :
according to the Python input of the function ($input) feeds the arguments ($1, $2...) ti the C++ function

freearg:
delete / free whatever is new / malloc in typemap(in)

typemap argout
defines the Python function return ($result) from the C++ args ($1, $2...)
*/

%typemap(in) (double* p, int len) %{
    if(!PyLong_Check($input))
        SWIG_exception(SWIG_TypeError, "expected integer");
    $2 = PyLong_AsUnsignedLong($input);
    $1 = new double[$2];
%}

%typemap(freearg) (double* p, int len) %{
    delete($1);
%}

// version handling
#if SWIG_VERSION >= 0x040300
  // SWIG 4.3.0+ use a new three argument form with $isvoid flag
  %typemap(argout) (double* p, int len) {
    PyObject* list = PyList_New($2);
    for (int i = 0; i < $2; ++i) {
        PyList_SET_ITEM(list, i, PyFloat_FromDouble($1[i]));
    }
    $result = SWIG_Python_AppendOutput($result, list, $isvoid);
  }
#else
  // SWIG < 4.3.0 fall back to the older AppendOutput form
  %typemap(argout) (double* p, int len) {
    PyObject* list = PyList_New($2);
    for (int i = 0; i < $2; ++i) {
        PyList_SET_ITEM(list, i, PyFloat_FromDouble($1[i]));
    }
    $result = SWIG_Python_AppendOutput($result, list);
  }
#endif

%typemap(in) (int numel, double* q) %{
    if (PyList_Check($input)) {
        $1 = PyList_Size($input);
        $2 = new double[$1];
        for (int i = 0; i < $1; i++) {
            PyObject *o = PyList_GetItem($input, i);
            double tmp = PyFloat_AsDouble(o);
            if(PyErr_Occurred())
                SWIG_fail;
            $2[i] = PyFloat_AsDouble(o);
        }
    } else {
        PyErr_SetString(PyExc_TypeError, "not a list");
        return NULL;
    }
%}


%typemap(freearg) (int numel, double* q) %{
    delete($2);
%}


%typemap(in) (int* p, int len) %{
    if(!PyLong_Check($input))
        SWIG_exception(SWIG_TypeError, "expected integer");
    $2 = PyLong_AsUnsignedLong($input);
    $1 = new int[$2];
%}

%typemap(freearg) (int* p, int len) %{
    delete($1);
%}

#if SWIG_VERSION >= 0x040300
  // SWIG 4.3.0+ use a new three argument form with $isvoid flag
  %typemap(argout) (int* p, int len) {
    PyObject* list = PyList_New($2);
    for (int i = 0; i < $2; ++i) {
      PyList_SET_ITEM(list, i, PyLong_FromLong($1[i]));
    }
    $result = SWIG_Python_AppendOutput($result, list, $isvoid);
  }
#else
  // SWIG < 4.3.0 fall back to the older AppendOutput form
  %typemap(argout) (int* p, int len) {
    PyObject* list = PyList_New($2);
    for (int i = 0; i < $2; ++i) {
      PyList_SET_ITEM(list, i, PyLong_FromLong($1[i]));
    }
    $result = SWIG_Python_AppendOutput($result, list);
  }
#endif



%typemap(in) (int numel, int* q) %{
    if (PyList_Check($input)) {
        $1 = PyList_Size($input);
        $2 = new int[$1];
        for (int i = 0; i < $1; i++) {
            PyObject *o = PyList_GetItem($input, i);
            double tmp = PyLong_AsLong(o);
            if(PyErr_Occurred())
                SWIG_fail;
            $2[i] = PyLong_AsLong(o);
        }
    } else {
        PyErr_SetString(PyExc_TypeError, "not a list");
        return NULL;
    }
%}

%typemap(freearg) (int numel, int* q) %{
    delete($2);
%}


%typemap(in) (double* mat, int rows, int cols) %{
    if (PyList_Check($input)) {
        $2 = PyList_Size($input);
        $3 = PyList_Size(PyList_GetItem($input, 0));
        $1 = new double[$2 * $3];
        for (int i = 0; i < $2; i++) {
            for (int j = 0; j < $3; j++) {
                PyObject *o = PyList_GetItem(PyList_GetItem($input, i), j);
                // TODO: check what's this line for
                double tmp = PyFloat_AsDouble(o);
                if(PyErr_Occurred())
                    SWIG_fail;
                $1[i * $3 + j] = PyFloat_AsDouble(o);
            }
        }
    } else {
        PyErr_SetString(PyExc_TypeError, "not a list");
        return NULL;
    }
%}

%typemap(freearg) (double* mat, int rows, int cols) %{
    delete($1);
%}

#endif             // --------------------------------------------------------------------- PYTHON

// Eigen::Index is a std::ptrdiff_t. Without this typedef SWIG treats it as an opaque type, so
// no function taking a size (e.g. the ChState/ChStateDelta constructors) accepts an integer.
namespace Eigen {
typedef long long Index;
}

#ifdef SWIGPYTHON  // --------------------------------------------------------------------- PYTHON

// Vectors of indices (of nodes, for example), for all modules, which import this file. A module that wrapped them itself
// would leave Python two types for one C++ type, and an object of the one could not be passed where the other is expected.
%template(vector_uint) std::vector<unsigned int>;

// ChSparseMatrix, the Eigen sparse matrix with double values, row-major storage and int indices. As for ChMatrixDynamic,
// SWIG sees only this declaration of the Eigen class, so that every function with a ChSparseMatrix argument or result
// can be used. The matrix is set and read as triplets: row indices, column indices and values.

%{
#include <climits>
#include <stdexcept>

// Items of a Python sequence (list, tuple, NumPy array) as indices; throws if the object is not a sequence or an item
// is not an integer.
static std::vector<int> ChSequenceToIndices(PyObject* sequence, const char* name) {
    PyObject* fast = PySequence_Fast(sequence, "");
    if (!fast) {
        PyErr_Clear();
        throw std::invalid_argument(std::string("ChSparseMatrix: ") + name + " is not a sequence");
    }
    const Py_ssize_t size = PySequence_Fast_GET_SIZE(fast);
    std::vector<int> indices(size);
    for (Py_ssize_t i = 0; i < size; ++i) {
        PyObject* index = PyNumber_Index(PySequence_Fast_GET_ITEM(fast, i));
        long value = index ? PyLong_AsLong(index) : -1;
        Py_XDECREF(index);
        if (PyErr_Occurred() || value < INT_MIN || value > INT_MAX) {
            PyErr_Clear();
            Py_DECREF(fast);
            throw std::invalid_argument(std::string("ChSparseMatrix: ") + name + " holds an item that is not an integer index");
        }
        indices[i] = int(value);
    }
    Py_DECREF(fast);
    return indices;
}

// Items of a Python sequence (list, tuple, NumPy array) as numbers; throws if the object is not a sequence or an item is
// not a number.
static std::vector<double> ChSequenceToValues(PyObject* sequence, const char* name) {
    PyObject* fast = PySequence_Fast(sequence, "");
    if (!fast) {
        PyErr_Clear();
        throw std::invalid_argument(std::string("ChSparseMatrix: ") + name + " is not a sequence");
    }
    const Py_ssize_t size = PySequence_Fast_GET_SIZE(fast);
    std::vector<double> values(size);
    for (Py_ssize_t i = 0; i < size; ++i) {
        values[i] = PyFloat_AsDouble(PySequence_Fast_GET_ITEM(fast, i));
        if (PyErr_Occurred()) {
            PyErr_Clear();
            Py_DECREF(fast);
            throw std::invalid_argument(std::string("ChSparseMatrix: ") + name + " holds an item that is not a number");
        }
    }
    Py_DECREF(fast);
    return values;
}
%}

namespace Eigen {
template <typename Scalar, int Options = 0, typename StorageIndex = int>
class SparseMatrix {
  public:
    SparseMatrix();
};
}

%template(ChSparseMatrix) Eigen::SparseMatrix<double, Eigen::RowMajor, int>;

%extend Eigen::SparseMatrix<double, Eigen::RowMajor, int> {
    public:
        // A rows x cols matrix with no entries.
        SparseMatrix(int rows, int cols) {
            if (rows < 0 || cols < 0)
                throw std::invalid_argument("ChSparseMatrix: negative number of rows or columns");
            return new Eigen::SparseMatrix<double, Eigen::RowMajor, int>(rows, cols);
        }

        int GetRows() const { return int($self->rows()); }

        int GetColumns() const { return int($self->cols()); }

        // Number of stored entries.
        int GetNumNonZeros() const { return int($self->nonZeros()); }

        // Value of an entry, zero if it is not stored.
        double GetItem(int row, int col) const {
            if (row < 0 || row >= $self->rows() || col < 0 || col >= $self->cols())
                throw std::out_of_range("ChSparseMatrix: entry (" + std::to_string(row) + ", " + std::to_string(col) + ") is outside the matrix");
            return $self->coeff(row, col);
        }

        // Set an entry, or add to it, inserting it if it is not stored.
        void SetElement(int row, int col, double value, bool overwrite = true) {
            if (row < 0 || row >= $self->rows() || col < 0 || col >= $self->cols())
                throw std::out_of_range("ChSparseMatrix: entry (" + std::to_string(row) + ", " + std::to_string(col) + ") is outside the matrix");
            $self->SetElement(row, col, value, overwrite);
        }

        // Replace all entries with the given triplets (sequences of equal length); duplicate entries are summed.
        void SetFromTriplets(PyObject* rows, PyObject* cols, PyObject* values) {
            const std::vector<int> r = ChSequenceToIndices(rows, "rows");
            const std::vector<int> c = ChSequenceToIndices(cols, "cols");
            const std::vector<double> v = ChSequenceToValues(values, "values");
            if (r.size() != v.size() || c.size() != v.size())
                throw std::invalid_argument("ChSparseMatrix: rows, cols and values have different lengths");
            std::vector<Eigen::Triplet<double>> triplets;
            triplets.reserve(v.size());
            for (size_t k = 0; k < v.size(); ++k) {
                if (r[k] < 0 || r[k] >= $self->rows() || c[k] < 0 || c[k] >= $self->cols())
                    throw std::out_of_range("ChSparseMatrix: triplet " + std::to_string(k) + " is outside the matrix");
                triplets.emplace_back(r[k], c[k], v[k]);
            }
            $self->setFromTriplets(triplets.begin(), triplets.end());
        }

        // The stored entries in row-major order, as a tuple of three lists: row indices, column indices and values.
        PyObject* GetTriplets() const {
            std::vector<int> r, c;
            std::vector<double> v;
            for (int i = 0; i < $self->outerSize(); ++i) {
                for (Eigen::SparseMatrix<double, Eigen::RowMajor, int>::InnerIterator it(*$self, i); it; ++it) {
                    r.push_back(int(it.row()));
                    c.push_back(int(it.col()));
                    v.push_back(it.value());
                }
            }
            const Py_ssize_t size = Py_ssize_t(v.size());
            PyObject* rows = PyList_New(size);
            PyObject* cols = PyList_New(size);
            PyObject* values = PyList_New(size);
            for (Py_ssize_t k = 0; k < size; ++k) {
                PyList_SET_ITEM(rows, k, PyLong_FromLong(r[k]));
                PyList_SET_ITEM(cols, k, PyLong_FromLong(c[k]));
                PyList_SET_ITEM(values, k, PyFloat_FromDouble(v[k]));
            }
            return Py_BuildValue("(NNN)", rows, cols, values);
        }
};

%pythoncode %{

def _ChSparseMatrix_from_scipy(matrix):
    """Return a new ChSparseMatrix with the entries of a SciPy sparse matrix or array (duplicate entries are summed)."""
    coo = matrix.tocoo()
    result = ChSparseMatrix(coo.shape[0], coo.shape[1])
    result.SetFromTriplets(coo.row.tolist(), coo.col.tolist(), coo.data.tolist())
    return result

def _ChSparseMatrix_to_scipy(self):
    """Return a SciPy CSR matrix with the entries of this matrix (requires SciPy)."""
    import scipy.sparse
    rows, cols, values = self.GetTriplets()
    return scipy.sparse.csr_matrix((values, (rows, cols)), shape=(self.GetRows(), self.GetColumns()))

ChSparseMatrix.from_scipy = staticmethod(_ChSparseMatrix_from_scipy)
ChSparseMatrix.to_scipy = _ChSparseMatrix_to_scipy
ChSparseMatrix.__getitem__ = lambda self, index: self.GetItem(index[0], index[1])
ChSparseMatrix.__setitem__ = lambda self, index, value: self.SetElement(index[0], index[1], value)
%}

#endif             // --------------------------------------------------------------------- PYTHON

template <typename Real = double>
class chrono::ChMatrixDynamic : public Eigen::Matrix<Real, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> {
    public:
        ChMatrixDynamic() : Eigen::Matrix<Real, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>() {}
        ChMatrixDynamic(int r, int c) {
            Eigen::Matrix<Real, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>();
            this->resize(r,c);
        }
};

%template(ChMatrixDynamicd) chrono::ChMatrixDynamic<double>;

template <typename T = double, int N, int M>
class chrono::ChMatrixNM : public Eigen::Matrix<T, M, N, Eigen::RowMajor> {
	public:
		ChMatrixNM() : Eigen::Matrix<T, M, N, Eigen::RowMajor>() {}

};

template <typename T = double>
class chrono::ChVectorDynamic : public Eigen::Matrix<T, Eigen::Dynamic, 1, Eigen::ColMajor> {
    public:
        ChVectorDynamic() : Eigen::Matrix<T, Eigen::Dynamic, 1, Eigen::ColMajor>() {}
        ChVectorDynamic(int r) {
            Eigen::Matrix<T, Eigen::Dynamic, 1, Eigen::ColMajor>();
            this->resize(r);
        }
};

%template(ChVectorDynamicd) chrono::ChVectorDynamic<double>;

%extend chrono::ChVectorDynamic<double> {
    public:
        double GetItem(int i) {
            return (*$self)(i);
        }

        void SetItem(int i, double v) {
            (*$self)(i) = v;
        }

        const int Size() {
            const int r = $self->rows();
            return r;
        }

        void GetVectorData(double* p, int len) {
            for (int i = 0; i < len; i++){
                p[i] =  (double)(*$self)(i);
            }
        }

        void SetVect(int numel, double* q){
            ($self)->resize(numel);
            for (int i = 0; i < numel; i++){
                (*$self)(i) = q[i];
            }
        }

        void SetZero() {
            for (int i = 0; i < $self->rows(); i++)
                (*$self)(i) = 0;
        }
};

%template(ChVectorDynamicI) chrono::ChVectorDynamic<int>;

%extend chrono::ChVectorDynamic<int> {
    public:
        int SetItem(int i) {
            return (*$self)(i);
        }

        void GetItem(int i, int v) {
            (*$self)(i) = v;
        }

        const int Size() {
            const int r = $self->rows();
            return r;
        }

        void GetVectorData(int* p, int len) {
            for (int i = 0; i < len; i++){
                p[i] =  (int)(*$self)(i);
            }
        }

        void SetVect(int numel, int* q){
            ($self)->resize(numel);
            for (int i = 0; i < numel; i++){
                (*$self)(i) = q[i];
            }
        }

        void SetZero() {
            for (int i = 0; i < $self->rows(); i++)
                (*$self)(i) = 0;
        }
};


%extend chrono::ChMatrixDynamic<double> {
    public:
    
#ifdef CHRONO_PYTHON_NUMPY
        ChMatrixDynamic(double* a, int rows, int cols) {
            auto* m = new chrono::ChMatrixDynamic<double>(rows, cols);

            for (int i = 0; i < rows; i++) {
                for (int j = 0; j < cols; j++) {
                    (*m)(i, j) = a[i*cols + j];
                }
            }
            return m;
        }
#endif
        // these functions are also argument-templated, so we need to specify the types
        // ***SWIG template mechanism does not work here for operator() ***
        //%template(operator+) operator+<double>;
        //%template(operator-) operator-<double>;
        //%template(operator*) operator*<double>;
        /*ChMatrixDynamic<double> operator+(const ChMatrix<double>& matbis) 
                    { return $self->operator+(matbis);};
        ChMatrixDynamic<double> operator-(const ChMatrix<double>& matbis) 
                    { return $self->operator-(matbis);};
        ChMatrixDynamic<double> operator*(const ChMatrix<double>& matbis) 
                    { return $self->operator*(matbis);};*/

        double GetItem(int i, int j) {
            return (*$self)(i, j);
        }

        void SetItem(int i, int j, double v) {
            (*$self)(i, j) = v;
        }

        const int GetRows() {
            const int r = $self->rows();
            return r;
        }

        const int GetColumns() {
            const int c = $self->cols();
            return c;
        }

        void GetMatrixData(double* p, int len) {
            int c = $self->cols();
            //double matr[len];
            //double* matr = $self->data();
            for (int i = 0; i < len; i++){
                int ri = floor (i/c);
                int ci = i - c*ri;
                p[i] =  (double)(*$self)(ri, ci);
            }
        }

        void SetMatr(double* mat, int rows, int cols) {
            ($self)->resize(rows, cols);
            for (int i = 0; i < rows; i++){
                for (int j = 0; j < cols; j++){
                    (*$self)(i, j) = mat[i*cols + j];
                }
            }
        }

        void SetZero() {
            for (int i = 0; i < $self->rows(); i++) {
              for (int j = 0; j < $self->cols(); j++)
                (*$self)(i,j) = 0;
            }
        }

// NumPy integration: single-call conversion to numpy array
#ifdef CHRONO_PYTHON_NUMPY
		PyObject* to_numpy() {
            int rows = $self->rows(), cols = $self->cols();
			npy_intp dims[2] = {(npy_intp)rows, (npy_intp)cols};
			PyObject* array = PyArray_SimpleNew(2, dims, NPY_DOUBLE);
			if (!array) return NULL;
			double* dst = (double*)PyArray_DATA((PyArrayObject*)array);
			const double* src = $self->data();
            std::memcpy(dst, src, (rows * cols) * sizeof(double));
			return array;
		}
#endif
};


// Explicitly instruct SWIG to know about the type alias. This is to ensure the '&' operator is properly mapped for ChMatrix66d& uses.
namespace chrono {
    template <typename T, int N, int M>
    class ChMatrixNM;
    typedef ChMatrixNM<double, 6, 6> ChMatrix66d;
}

%template(ChMatrix66d) chrono::ChMatrixNM<double, 6, 6>;

%extend chrono::ChMatrixNM<double, 6, 6> {
    public:
        double GetItem(int i, int j) {
            return (*$self)(i, j);
        }

        void SetItem(int i, int j, double v) {
            (*$self)(i, j) = v;
        }

        const int GetRows() {
            return 6;
        }

        const int GetColumns() {
            return 6;
        }

        void GetMatrixData(double* p, int len) {
            int c = $self->cols();
            for (int i = 0; i < len; i++){
                int ri = floor (i/c);
                int ci = i - c*ri;
                p[i] =  (double)(*$self)(ri, ci);
            }
        }

        void SetMatr(double* mat, int rows, int cols) {
            for (int i = 0; i < 6; i++){
                for (int j = 0; j < 6; j++){
                    (*$self)(i, j) = mat[i*cols + j];
                }
            }
        }

        void SetZero() {
            for (int i = 0; i < 6; i++) {
              for (int j = 0; j < 6; j++)
                (*$self)(i,j) = 0;
            }
        }

// NumPy integration: single-call conversion to numpy array
#ifdef CHRONO_PYTHON_NUMPY
		PyObject* to_numpy() {
			npy_intp dims[2] = {6, 6};
			PyObject* array = PyArray_SimpleNew(2, dims, NPY_DOUBLE);
			if (!array) return NULL;
			double* dst = (double*)PyArray_DATA((PyArrayObject*)array);
			const double* src = $self->data();
            std::memcpy(dst, src, 36 * sizeof(double));
			return array;
		}
#endif
};

#ifdef SWIGPYTHON  // --------------------------------------------------------------------- PYTHON

// ADD PYTHON CODE

%pythoncode %{

def reshape(seq, rows, cols):
    return [list(u) for u in zip(*[iter(seq)] * cols)]

def GetMatr(self):
    cls = self.GetColumns()
    rws = self.GetRows()
    len = cls*rws
    lst = self.GetMatrixData(len)
    rs_list = reshape(lst, rws, cls)
    return rs_list

setattr(ChMatrixDynamicd, "GetMatr", GetMatr)

def GetVect(self):
    len = self.Size()
    lst = self.GetVectorData(len)
    rs_list = reshape(lst, len, 1)
    return rs_list

setattr(ChVectorDynamicd, "GetVect", GetVect)

def __vect_setitem(self,index,vals):
    if index >= self.Size() or index < 0:
        raise NameError('Bad index. Setting value at [{0}] in a vector of size {1}'.format(index,self.Size()))
    self.SetItem(index, vals)

def __vect_getitem(self,index):
    if index >= self.Size() or index < 0:
        raise NameError('Bad index. Getting value at [{0}] in a vector of size {1}'.format(index,self.Size()))
    return self.GetItem(index)

setattr(ChVectorDynamicd, "__getitem__", __vect_getitem)
setattr(ChVectorDynamicd, "__setitem__", __vect_setitem)

def __matr_setitem(self,index,vals):
    row = index[0];
    col = index[1];
    if row>=self.GetRows() or row <0:
        raise NameError('Bad row. Setting value at [{0},{1}] in a {2}x{3} matrix'.format(row,col,self.GetRows(),self.GetColumns()))
    if col>=self.GetColumns() or col <0:
        raise NameError('Bad column. Setting value at [{0},{1}] in a {2}x{3} matrix'.format(row,col,self.GetRows(),self.GetColumns()))
    self.SetItem(index[0],index[1],vals)

def __matr_getitem(self,index):
    row = index[0];
    col = index[1];
    if row>=self.GetRows() or row <0:
        raise NameError('Bad row. Getting value at [{0},{1}] in a {2}x{3} matrix'.format(row,col,self.GetRows(),self.GetColumns()))
    if col>=self.GetColumns() or col <0:
        raise NameError('Bad column. Getting value at [{0},{1}] in a {2}x{3} matrix'.format(row,col,self.GetRows(),self.GetColumns()))
    return self.GetItem(index[0],index[1])

setattr(ChMatrixDynamicd, "__getitem__", __matr_getitem)
setattr(ChMatrixDynamicd, "__setitem__", __matr_setitem)
%}

// NOTE: SWIG does not run its preprocessor inside a %pythoncode block, so an #ifdef
// placed there is emitted verbatim into the generated module as a Python comment and
// guards nothing. Close the block and test the macro at the interface level instead.
#ifdef CHRONO_PYTHON_NUMPY
%pythoncode %{

def __matrdyn_array__(self, dtype=None):
    import numpy as np
    a = self.to_numpy()
    return np.asarray(a, dtype=dtype) if dtype is not None else a

def __matr66_array__(self, dtype=None):
    import numpy as np
    a = self.to_numpy()
    return np.asarray(a, dtype=dtype) if dtype is not None else a

setattr(ChMatrixDynamicd, "__array__", __matrdyn_array__)
setattr(ChMatrix66d, "__array__", __matr66_array__)
%}
#endif

#endif             // --------------------------------------------------------------------- PYTHON

%ignore chrono::ChMatrixDynamic;
%include "../../../chrono/core/ChMatrix.h"
