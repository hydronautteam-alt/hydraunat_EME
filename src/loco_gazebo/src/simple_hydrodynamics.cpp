#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/common.hh>
#include <ignition/math/Vector3.hh>

namespace gazebo
{
  class SimpleHydrodynamics : public ModelPlugin
  {
  public:
    void Load(physics::ModelPtr _model, sdf::ElementPtr _sdf)
    {
      this->model = _model;

      // --- 1. SMART LINK FINDER ---
      auto links = _model->GetLinks();
      bool found_heavy = false;
      
      for (auto const& l : links) {
          if (l->GetInertial()->Mass() > 1.0) {
              this->link = l;
              found_heavy = true;
              break;
          }
      }

      if (!found_heavy) {
          std::cerr << "[Hydrodynamics] WARNING: No heavy link found! Defaulting to first link." << std::endl;
          this->link = links[0];
      }

      // --- 2. CONFIGURATION ---
      this->fluid_density = 997.0;
      this->g = 9.81;

      // --- 3. BUOYANCY VOLUME ---
      // User specified volume: 0.0152 m^3 (approx 15kg displacement)
     this->volume = 0.00602;

      std::cout << "[Hydrodynamics] Attached to: " << this->link->GetName() 
                << " | Mass: " << this->link->GetInertial()->Mass() << "kg"
                << " | Added Mass Enabled" << std::endl;

      // --- 4. DRAG COEFFICIENTS ---
      double drag_surge = 10.5;
      double drag_transverse = 80.0;
      double drag_rot = 20.0;

      this->drag_linear_coeff = ignition::math::Vector3d(drag_surge, drag_transverse, drag_transverse); 
      this->drag_angular_coeff = ignition::math::Vector3d(drag_rot, drag_rot, drag_rot); 

      // --- 5. STABILITY (Center of Buoyancy) ---
      // 5cm above Center of Mass
      this->center_of_buoyancy = ignition::math::Vector3d(0, 0, 0.08);

      // --- 6. ADDED MASS CONFIGURATION (NEW) ---
      // X (Surge): Low added mass (streamlined) -> 0.2kg
      // Y (Sway) & Z (Heave): High added mass (flat sides) -> 1.0kg
      this->added_mass_coeff = ignition::math::Vector3d(0.2, 1.0, 1.0);

      // Initialize timing and velocity for acceleration calculation
      this->last_time = this->model->GetWorld()->SimTime();
      this->last_lin_vel = ignition::math::Vector3d(0, 0, 0);

      this->updateConnection = event::Events::ConnectWorldUpdateBegin(
          std::bind(&SimpleHydrodynamics::OnUpdate, this));
    }

    void OnUpdate()
    {
      if (!this->link) return;

      ignition::math::Pose3d pose = this->link->WorldPose();
      
      // --- A. BUOYANCY ---
      double buoyancy_mag = this->fluid_density * this->g * this->volume;
      ignition::math::Vector3d buoyancy_force(0, 0, buoyancy_mag);
      this->link->AddForceAtRelativePosition(buoyancy_force, this->center_of_buoyancy);

      // --- B. DRAG (Quadratic) ---
      ignition::math::Vector3d lin_vel = this->link->WorldLinearVel();
      ignition::math::Vector3d ang_vel = this->link->WorldAngularVel();
      // Convert world velocity to body frame for correct drag application
      ignition::math::Vector3d lin_vel_body = pose.Rot().RotateVectorReverse(lin_vel);
      
      ignition::math::Vector3d drag_force_body;

      // Linear Drag: F = -C * v * |v|
      drag_force_body.X() = -this->drag_linear_coeff.X() * lin_vel_body.X() * fabs(lin_vel_body.X());
      drag_force_body.Y() = -this->drag_linear_coeff.Y() * lin_vel_body.Y() * fabs(lin_vel_body.Y());
      drag_force_body.Z() = -this->drag_linear_coeff.Z() * lin_vel_body.Z() * fabs(lin_vel_body.Z());

      this->link->AddRelativeForce(drag_force_body);
      
      // Angular Drag
      ignition::math::Vector3d drag_torque;
      drag_torque.X() = -this->drag_angular_coeff.X() * ang_vel.X() * fabs(ang_vel.X());
      drag_torque.Y() = -this->drag_angular_coeff.Y() * ang_vel.Y() * fabs(ang_vel.Y());
      drag_torque.Z() = -this->drag_angular_coeff.Z() * ang_vel.Z() * fabs(ang_vel.Z());
      
      this->link->AddRelativeTorque(drag_torque);

      // --- C. ADDED MASS (NEW IMPLEMENTATION) ---
      // Get current simulation time
      common::Time current_time = this->model->GetWorld()->SimTime();
      double dt = (current_time - this->last_time).Double();

      // Only calculate if time has advanced to avoid division by zero
      if (dt > 0.0001) {
          // Calculate Acceleration: (CurrentVel - LastVel) / dt
          ignition::math::Vector3d acceleration = (lin_vel_body - this->last_lin_vel) / dt;

          // Calculate Added Mass Force: F = - Mass_Added * Acceleration
          // This opposes changes in velocity
          ignition::math::Vector3d added_force;
          added_force.X() = -this->added_mass_coeff.X() * acceleration.X();
          added_force.Y() = -this->added_mass_coeff.Y() * acceleration.Y();
          added_force.Z() = -this->added_mass_coeff.Z() * acceleration.Z();

          this->link->AddRelativeForce(added_force);

          // Update history for next loop
          this->last_lin_vel = lin_vel_body;
          this->last_time = current_time;
      }
    }

  private:
    physics::ModelPtr model;
    physics::LinkPtr link;
    event::ConnectionPtr updateConnection;
    
    // Physical Constants
    double volume, fluid_density, g;
    
    // Coefficients
    ignition::math::Vector3d drag_linear_coeff;
    ignition::math::Vector3d drag_angular_coeff;
    ignition::math::Vector3d center_of_buoyancy;
    
    // Added Mass Variables
    ignition::math::Vector3d added_mass_coeff;
    ignition::math::Vector3d last_lin_vel;
    common::Time last_time;
  };

  GZ_REGISTER_MODEL_PLUGIN(SimpleHydrodynamics)
}
