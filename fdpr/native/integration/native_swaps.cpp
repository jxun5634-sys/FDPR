#include <Python.h>
#include <vector>

// Preserve the existing integer objects, random draws and swap order exactly.
static PyObject* guided_swaps(PyObject*,PyObject* args){
    PyObject *current,*target,*rng;double probability;
    if(!PyArg_ParseTuple(args,"OOdO",&current,&target,&probability,&rng))return nullptr;
    PyObject* result=PySequence_List(current);if(!result)return nullptr;
    PyObject* goal=PySequence_Fast(target,"Expected a permutation");if(!goal){Py_DECREF(result);return nullptr;}
    const Py_ssize_t n=PyList_GET_SIZE(result);
    if(PySequence_Fast_GET_SIZE(goal)!=n){Py_DECREF(result);Py_DECREF(goal);PyErr_SetString(PyExc_ValueError,"Permutation lengths differ");return nullptr;}
    std::vector<Py_ssize_t> positions(n),wanted(n);
    for(Py_ssize_t i=0;i<n;++i){
        long value=PyLong_AsLong(PyList_GET_ITEM(result,i));long destination=PyLong_AsLong(PySequence_Fast_GET_ITEM(goal,i));
        if(PyErr_Occurred() || value<0 || value>=n || destination<0 || destination>=n){Py_DECREF(result);Py_DECREF(goal);if(!PyErr_Occurred())PyErr_SetString(PyExc_ValueError,"Permutation is outside range(n)");return nullptr;}
        positions[value]=i;wanted[i]=destination;
    }
    PyObject* random=PyObject_GetAttrString(rng,"random");if(!random){Py_DECREF(result);Py_DECREF(goal);return nullptr;}
    for(Py_ssize_t i=0;i<n;++i){
        long present=PyLong_AsLong(PyList_GET_ITEM(result,i));if(present==wanted[i])continue;
        PyObject* draw=PyObject_CallNoArgs(random);if(!draw){Py_DECREF(random);Py_DECREF(goal);Py_DECREF(result);return nullptr;}
        const double value=PyFloat_AsDouble(draw);Py_DECREF(draw);
        if(PyErr_Occurred()){Py_DECREF(random);Py_DECREF(goal);Py_DECREF(result);return nullptr;}
        if(value<probability){
            const Py_ssize_t j=positions[wanted[i]];
            PyObject* displaced=PyList_GET_ITEM(result,i);PyObject* replacement=PyList_GET_ITEM(result,j);
            // Both references remain owned by the list; do not recreate values.
            PyList_SET_ITEM(result,i,replacement);PyList_SET_ITEM(result,j,displaced);
            positions[wanted[i]]=i;positions[present]=j;
        }
    }
    Py_DECREF(random);Py_DECREF(goal);return result;
}
static PyMethodDef methods[]={{"guided_swaps",guided_swaps,METH_VARARGS,"Exact implementation of the original guided swaps."},{nullptr,nullptr,0,nullptr}};
static PyModuleDef module={PyModuleDef_HEAD_INIT,"_fdpr_native_swaps",nullptr,-1,methods};
PyMODINIT_FUNC PyInit__fdpr_native_swaps(){return PyModule_Create(&module);}
