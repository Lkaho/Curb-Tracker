// Copyright 2019 Alexander Liniger

// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at

//     http://www.apache.org/licenses/LICENSE-2.0

// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
///////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////
// Based on C++/Model/integrator.h of https://github.com/alexliniger/MPCC,
// modified by the Curb-Tracker authors.

#pragma once

#include "mpc_controller/core/model.h"
#include "mpc_controller/core/types.h"

namespace mpcc{
class Integrator {
public:
    State RK4(const State &x, const Input &u,double ts) const;
    State EF(const State &x, const Input &u,double ts) const;
    State simTimeStep(const State &x, const Input &u,double ts) const;

    // Copies the model, so an Integrator never refers to an external Model.
    explicit Integrator(const Model &model);

    // Step of the RK4 sub-steps of simTimeStep [s].
    static constexpr double kFineTimeStep = 0.001;

private:
    Model model_;
};
}
