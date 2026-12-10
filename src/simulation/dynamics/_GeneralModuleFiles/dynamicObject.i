// SPDX-License-Identifier: ISC
// Copyright (c) 2026, Laboratory for Atmospheric and Space Physics, University of Colorado at Boulder

// Wraps DynamicObject. Modules include this file, not dynamicObject.h, so that
// every module wraps DynamicObject the same way.

// SWIG before 4.3.0 copies a by-value argument of a member method instead of
// moving it, so a std::unique_ptr parameter does not compile. Python gets a
// raw-pointer overload that takes ownership instead.
%ignore DynamicObject::setIntegrator(std::unique_ptr<StateVecIntegrator>);

// Release ownership from the Python object, and refuse an object that Python
// does not own, the same as the std::unique_ptr typemap does.
%typemap(in, noblock=1) StateVecIntegrator *newIntegrator (void *argp = 0, int res = 0) {
  res = SWIG_ConvertPtr($input, &argp, $descriptor(StateVecIntegrator *), SWIG_POINTER_RELEASE | %convertptr_flags);
  if (!SWIG_IsOK(res)) {
    if (res == SWIG_ERROR_RELEASE_NOT_OWNED) {
      %releasenotowned_fail(res, "StateVecIntegrator *", $symname, $argnum);
    } else {
      %argument_fail(res, "StateVecIntegrator *", $symname, $argnum);
    }
  }
  $1 = (StateVecIntegrator *)argp;
}

%include <simulation/dynamics/_GeneralModuleFiles/dynamicObject.h>

%extend DynamicObject {
    /** Replaces the integrator in use. The dynamic object takes ownership of the new integrator. */
    void setIntegrator(StateVecIntegrator *newIntegrator) {
        $self->setIntegrator(std::unique_ptr<StateVecIntegrator>(newIntegrator));
    }
}
