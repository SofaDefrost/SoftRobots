/******************************************************************************
*                 SOFA, Simulation Open-Framework Architecture                *
*                    (c) 2006 INRIA, USTL, UJF, CNRS, MGH                     *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU Lesser General Public License as published by    *
* the Free Software Foundation; either version 2.1 of the License, or (at     *
* your option) any later version.                                             *
*                                                                             *
* This program is distributed in the hope that it will be useful, but WITHOUT *
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or       *
* FITNESS FOR A PARTICULAR PURPOSE. See the GNU Lesser General Public License *
* for more details.                                                           *
*                                                                             *
* You should have received a copy of the GNU Lesser General Public License    *
* along with this program. If not, see <http://www.gnu.org/licenses/>.        *
*******************************************************************************
*                           Plugin SoftRobots                                 *
*                                                                             *
* This plugin is also distributed under the GNU LGPL (Lesser General          *
* Public License) license with the same conditions than SOFA.                 *
*                                                                             *
* Contributors: Defrost team  (INRIA, University of Lille, CNRS,              *
*               Ecole Centrale de Lille)                                      *
*                                                                             *
* Contact information: https://project.inria.fr/softrobot/contact/            *
******************************************************************************/
#pragma once

#include <sofa/core/behavior/BaseLagrangianConstraint.h>

#include <SoftRobots/component/initSoftRobots.h>

namespace softrobots::behavior
{

using sofa::type::vector;

/**
 *  \brief Component computing inverse problem constraints within a simulated body.
 *
 *  This class defines the abstract API common to all inverse problem constraints.
 */

class SOFA_SOFTROBOTS_API SoftRobotsBaseConstraint : public sofa::core::behavior::BaseLagrangianConstraint
{
public:

    SOFA_CLASS(SoftRobotsBaseConstraint, sofa::core::behavior::BaseLagrangianConstraint);

    // Used by the constraint solver to build the inverse problem
    enum ConstraintType
    {
        ACTUATOR,
        EFFECTOR,
        SENSOR,
        EQUALITY
    };

    ConstraintType m_constraintType;

    /// Returns if the constraint has a maximum value for delta or not
    bool hasDeltaMax() const;

    /// Returns if the constraint has a minimum value for delta or not
    bool hasDeltaMin() const;

    /// Returns if the constraint has an equal constraint value for delta or not
    bool hasDeltaEqual() const;


    /// Returns if the constraint has a maximum value for lambda or not
    bool hasLambdaMax() const;

    /// Returns if the constraint has a minimum value for lambda or not
    bool hasLambdaMin() const;

    /// Returns if the constraint has an equal constraint value for lambda or not
    bool hasLambdaEqual() const;

    /// Returns if the constraint has an initial value for lambda or not
    bool hasLambdaInit() const;


    /// Returns if the constraint has an epsilon value that can be used to prioritize the constraint (for actuator with inverse problem)
    bool hasEnergyWeight() const;


    /// Accessor to maximum value of delta
    SReal getDeltaMax(const size_t i) const;
    vector<double> getDeltaMax() const;

    /// Accessor to minimum value of delta
    SReal getDeltaMin(const size_t i) const;
    vector<double> getDeltaMin() const;

    /// Accessor to equal constraint value of delta
    SReal getDeltaEqual(const size_t i) const;


    /// Accessor to maximum value of lambda
    SReal getLambdaMax(const size_t i) const;
    vector<double> getLambdaMax() const;

    /// Accessor to maximum value of lambda
    SReal getLambdaMin(const size_t i) const;
    vector<double> getLambdaMin() const;

    /// Accessor to equal constraint value of lambda
    SReal getLambdaEqual(const size_t i) const;

    /// Accessor to initial value of lambda
    SReal getLambdaInit(const size_t i) const;


    /// Accessor to epsilon value that can be used to prioritize the constraint (for actuator with inverse problem)
    SReal getEnergyWeight() const;


    /// Accessor to lambda
    const sofa::core::objectmodel::Data<vector<double>>& getLambda() const;

    /// Accessor to delta
    const sofa::core::objectmodel::Data<vector<double>>& getDelta() const;


    /// Accessor to nbLines value
    unsigned int getNbLines() const;

    /// By default, the data d_lambda is described as a force. Depending on the constraint, this can change (e.g., to pressure)
    void setLambdaNameAndHelp(const std::string& name, const std::string& help);
    void setLambdaName(const std::string& name);
    void setLambdaHelp(const std::string& help);

    /// By default, the data d_delta is described as a displacement. Depending on the constraint, this can change (e.g., to volume growth)
    void setDeltaNameAndHelp(const std::string& name, const std::string& help);
    void setDeltaName(const std::string& name);
    void setDeltaHelp(const std::string& help);


    /// Allows the constraint to access the results. Called from QPInverseProblemSolver.
    virtual void storeResults(vector<double> &lambda, vector<double> &delta);
    virtual void storeResults(vector<double> &delta);

    virtual vector<std::string> getBaseConstraintIdentifiers() override final
    {
        vector<std::string> ids = getSoftRobotsConstraintIdentifiers();
        ids.push_back("SoftRobots");
        return ids;
    }

protected:

    SoftRobotsBaseConstraint();

    ~SoftRobotsBaseConstraint() override {}

    virtual vector<std::string> getSoftRobotsConstraintIdentifiers(){ return {}; }
    void resizeConstraints(const sofa::Size& size);

    sofa::core::objectmodel::Data<vector<double>> d_lambda;
    sofa::core::objectmodel::Data<vector<double>> d_delta;

    unsigned int m_nbLines; ///< Constraint nbLines in the constraints matrix

    bool m_hasDeltaMax;
    bool m_hasDeltaMin;
    bool m_hasDeltaEqual;

    bool m_hasLambdaMax;
    bool m_hasLambdaMin;
    bool m_hasLambdaEqual;
    bool m_hasLambdaInit;

    bool m_hasEnergyWeight;

    vector<double> m_deltaMax;
    vector<double> m_deltaMin;
    vector<double> m_deltaEqual;

    vector<double> m_lambdaMax;
    vector<double> m_lambdaMin;
    vector<double> m_lambdaEqual;
    vector<double> m_lambdaInit;

    double m_energyWeight;
};

} // namespace
