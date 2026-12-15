#define PY_SSIZE_T_CLEAN
#define NPY_NO_DEPRECATED_API NPY_1_7_API_VERSION
#include <Python.h>
#include <numpy/arrayobject.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <memory>
#include <vector>

namespace {
constexpr double gravity_constant = 9.80665;
constexpr char capsule_name[] = "la77_net_wrench.compensation_model";
struct Model {
  std::vector<double> anchors, alpha, anchor_norms;
  // Each rotation contains origin, axis outer product, and skew, row-major.
  std::vector<double> rotations;
  std::vector<int> joint_indices;
  std::array<double, 9> final_rotation;
  std::array<double, 3> first;
  std::array<double, 6> bias;
  std::array<double, 6> raw_units;
  double mass, inverse_scale;
};

struct ArrayDeleter {
  void operator()(PyArrayObject* array) const { Py_XDECREF(array); }
};
using Array = std::unique_ptr<PyArrayObject, ArrayDeleter>;

Array as_array(PyObject* value) {
  return Array(reinterpret_cast<PyArrayObject*>(
      PyArray_FROM_OTF(value, NPY_DOUBLE, NPY_ARRAY_CARRAY_RO)));
}

bool shape(PyArrayObject* a, int dimensions, npy_intp columns) {
  return PyArray_NDIM(a) == dimensions && PyArray_DIM(a, dimensions - 1) == columns;
}

bool finite(PyArrayObject* a) {
  const auto* data = static_cast<const double*>(PyArray_DATA(a));
  for (npy_intp i = 0; i < PyArray_SIZE(a); ++i) {
    if (!std::isfinite(data[i])) return false;
  }
  return true;
}

std::vector<double> copy(PyArrayObject* a) {
  auto* data = static_cast<const double*>(PyArray_DATA(a));
  return {data, data + PyArray_SIZE(a)};
}

void release_model(PyObject* capsule) {
  delete static_cast<Model*>(PyCapsule_GetPointer(capsule, capsule_name));
}

PyObject* prepare(PyObject*, PyObject* args) {
  PyObject *anchors_obj, *alpha_obj, *rotations_obj, *indices_obj;
  PyObject *final_obj, *first_obj, *bias_obj, *raw_units_obj;
  double mass, scale;
  if (!PyArg_ParseTuple(args, "OOOOOOOddO", &anchors_obj, &alpha_obj,
                        &rotations_obj, &indices_obj, &final_obj, &first_obj,
                        &bias_obj, &mass, &scale, &raw_units_obj)) return nullptr;
  auto anchors = as_array(anchors_obj), alpha = as_array(alpha_obj);
  auto rotations = as_array(rotations_obj), indices = as_array(indices_obj);
  auto final_rotation = as_array(final_obj), first = as_array(first_obj);
  auto bias = as_array(bias_obj);
  auto raw_units = as_array(raw_units_obj);
  if (!anchors || !alpha || !rotations || !indices || !final_rotation ||
      !first || !bias || !raw_units) return nullptr;
  if (!shape(anchors.get(), 2, 17) || !shape(alpha.get(), 2, 6) ||
      PyArray_DIM(anchors.get(), 0) != PyArray_DIM(alpha.get(), 0) ||
      !shape(rotations.get(), 2, 27) || PyArray_NDIM(indices.get()) != 1 ||
      PyArray_SIZE(indices.get()) != PyArray_DIM(rotations.get(), 0) ||
      !shape(final_rotation.get(), 2, 3) || PyArray_DIM(final_rotation.get(), 0) != 3 ||
      !shape(first.get(), 1, 3) || !shape(bias.get(), 1, 6) || !shape(raw_units.get(), 1, 6)) {
    PyErr_SetString(PyExc_ValueError, "Invalid native compensation dimensions");
    return nullptr;
  }
  for (auto* a : {anchors.get(), alpha.get(), rotations.get(), indices.get(),
                  final_rotation.get(), first.get(), bias.get(), raw_units.get()}) {
    if (!finite(a)) {
      PyErr_SetString(PyExc_ValueError, "Nonfinite native model parameter");
      return nullptr;
    }
  }
  if (!std::isfinite(mass) || mass <= 0 || !std::isfinite(scale) || scale <= 0) {
    PyErr_SetString(PyExc_ValueError, "Invalid native scale, mass or raw units");
    return nullptr;
  }
  try {
    auto model = std::make_unique<Model>();
    model->anchors = copy(anchors.get());
    model->alpha = copy(alpha.get());
    model->rotations = copy(rotations.get());
    for (double index : copy(indices.get())) {
      if (index < 0 || index >= 7 || index != std::floor(index)) {
        PyErr_SetString(PyExc_ValueError, "Invalid native rotation joint index");
        return nullptr;
      }
      model->joint_indices.push_back(static_cast<int>(index));
    }
    std::copy_n(static_cast<const double*>(PyArray_DATA(final_rotation.get())), 9,
                model->final_rotation.begin());
    std::copy_n(static_cast<const double*>(PyArray_DATA(first.get())), 3, model->first.begin());
    std::copy_n(static_cast<const double*>(PyArray_DATA(bias.get())), 6, model->bias.begin());
    std::copy_n(static_cast<const double*>(PyArray_DATA(raw_units.get())), 6, model->raw_units.begin());
    for (double unit : model->raw_units) {
      if (unit <= 0) {
        PyErr_SetString(PyExc_ValueError, "Native raw units must be positive");
        return nullptr;
      }
    }
    model->mass = mass;
    model->inverse_scale = -.5 / (scale * scale);
    for (npy_intp i = 0; i < PyArray_DIM(anchors.get(), 0); ++i) {
      double norm = 0;
      for (int j = 0; j < 17; ++j) norm += model->anchors[i*17+j] * model->anchors[i*17+j];
      model->anchor_norms.push_back(norm);
    }
    PyObject* capsule = PyCapsule_New(model.get(), capsule_name, release_model);
    if (capsule) model.release();
    return capsule;
  } catch (const std::exception& exc) {
    PyErr_SetString(PyExc_RuntimeError, exc.what());
    return nullptr;
  }
}

std::array<double, 3> multiply(const std::array<double, 3>& v, const double* m) {
  std::array<double, 3> result{};
  for (int j = 0; j < 3; ++j) {
    result[j] = v[0]*m[j] + v[1]*m[3+j] + v[2]*m[6+j];
  }
  return result;
}

PyObject* compensate(PyObject*, PyObject* args) {
  PyObject *capsule, *joints_obj, *counts_obj;
  if (!PyArg_ParseTuple(args, "OOO", &capsule, &joints_obj, &counts_obj)) return nullptr;
  auto* model = static_cast<Model*>(PyCapsule_GetPointer(capsule, capsule_name));
  if (!model) return nullptr;
  auto joints = as_array(joints_obj), counts = as_array(counts_obj);
  if (!joints || !counts) return nullptr;
  if (!shape(joints.get(), 2, 7) || !shape(counts.get(), 2, 6) ||
      PyArray_DIM(joints.get(), 0) != PyArray_DIM(counts.get(), 0)) {
    PyErr_SetString(PyExc_ValueError, "Expected Nx7 joints and Nx6 raw counts");
    return nullptr;
  }
  if (!finite(joints.get()) || !finite(counts.get())) {
    PyErr_SetString(PyExc_ValueError, "Nonfinite joint or raw count input");
    return nullptr;
  }
  npy_intp dimensions[] = {PyArray_DIM(joints.get(), 0), 6};
  Array net(reinterpret_cast<PyArrayObject*>(PyArray_SimpleNew(2, dimensions, NPY_DOUBLE)));
  Array raw(reinterpret_cast<PyArrayObject*>(PyArray_SimpleNew(2, dimensions, NPY_DOUBLE)));
  Array load(reinterpret_cast<PyArrayObject*>(PyArray_SimpleNew(2, dimensions, NPY_DOUBLE)));
  if (!net || !raw || !load) return nullptr;
  const auto* q = static_cast<const double*>(PyArray_DATA(joints.get()));
  const auto* counts_data = static_cast<const double*>(PyArray_DATA(counts.get()));
  auto* net_data = static_cast<double*>(PyArray_DATA(net.get()));
  auto* raw_data = static_cast<double*>(PyArray_DATA(raw.get()));
  auto* load_data = static_cast<double*>(PyArray_DATA(load.get()));
  // Fixed-size scratch is reused across rows. No Python calls or heap allocations
  // occur in the numerical loop. No fast-math or target-host instructions.
  for (npy_intp row = 0; row < dimensions[0]; ++row) {
    double feature[17], cosine[7], sine[7];
    for (int j = 0; j < 7; ++j) {
      sine[j] = std::sin(q[row*7+j]);
      cosine[j] = std::cos(q[row*7+j]);
      feature[3+j] = sine[j];
      feature[10+j] = cosine[j];
    }
    std::array<double, 3> g{0, 0, -gravity_constant};
    for (std::size_t j = 0; j < model->joint_indices.size(); ++j) {
      const double* rotation = model->rotations.data() + j*27;
      g = multiply(g, rotation);
      const auto outer = multiply(g, rotation + 9), skew = multiply(g, rotation + 18);
      const auto index = model->joint_indices[j];
      for (int k = 0; k < 3; ++k) {
        g[k] = cosine[index]*g[k] + (1-cosine[index])*outer[k] + sine[index]*skew[k];
      }
    }
    g = multiply(g, model->final_rotation.data());
    double norm = 0;
    for (int j = 0; j < 3; ++j) feature[j] = g[j] / gravity_constant;
    for (double value : feature) norm += value*value;
    double correction[6]{};
    for (std::size_t a = 0; a < model->anchor_norms.size(); ++a) {
      double dot = 0;
      for (int j = 0; j < 17; ++j) dot += feature[j]*model->anchors[a*17+j];
      const double distance = std::fmax(0., -2*dot + model->anchor_norms[a] + norm);
      const double weight = std::exp(distance * model->inverse_scale);
      for (int j = 0; j < 6; ++j) correction[j] += weight*model->alpha[a*6+j];
    }
    const auto& f = model->first;
    const double physical[] = {model->mass*g[0], model->mass*g[1], model->mass*g[2],
                              f[1]*g[2]-f[2]*g[1], f[2]*g[0]-f[0]*g[2], f[0]*g[1]-f[1]*g[0]};
    for (int j = 0; j < 6; ++j) {
      const auto index = row*6+j;
      load_data[index] = physical[j] + model->bias[j] + correction[j];
      raw_data[index] = counts_data[index] / model->raw_units[j];
      net_data[index] = raw_data[index] - load_data[index];
      if (!std::isfinite(net_data[index]) || !std::isfinite(load_data[index])) {
        PyErr_SetString(PyExc_ValueError, "Nonfinite native compensation output");
        return nullptr;
      }
    }
  }
  return Py_BuildValue("NNN", net.release(), raw.release(), load.release());
}

PyMethodDef methods[] = {
    {"prepare", prepare, METH_VARARGS, "Compile immutable validated model arrays."},
    {"compensate", compensate, METH_VARARGS, "Gravity, physical load and RBF compensation."},
    {nullptr, nullptr, 0, nullptr}};
PyModuleDef module = {PyModuleDef_HEAD_INIT, "_native", nullptr, -1, methods};
}  // namespace

PyMODINIT_FUNC PyInit__native() {
  import_array();
  return PyModule_Create(&module);
}
