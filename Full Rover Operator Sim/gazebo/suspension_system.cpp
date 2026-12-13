#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double_v.pb.h>
#include <gz/transport/Node.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <sdf/Element.hh>

namespace terra
{
class SuspensionSystem final : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate
{
  struct Point { double q, length, ratio; };
  struct Span { double q, d, y, m, c, b; };

  public: void Configure(
      const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &s,
      gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    model = gz::sim::Model(entity);
    k = s->Get<double>("spring_n_m", 0.).first;
    preload = s->Get<double>("preload_m", 0.).first;
    compression = s->Get<double>("compression_n_s_m", 0.).first;
    rebound = s->Get<double>("rebound_n_s_m", 0.).first;
    extended = s->Get<double>("extended_m", 0.).first;
    compressed = s->Get<double>("compressed_m", 0.).first;
    forceLimit = s->Get<double>("max_wheel_force_n", 0.).first;
    std::istringstream stream(s->Get<std::string>("curve", "").first);
    std::vector<Point> points;
    for (Point p; stream >> p.q >> p.length >> p.ratio;)
    {
      if (!std::isfinite(p.q) || !std::isfinite(p.length) ||
          !std::isfinite(p.ratio) || p.ratio <= 0. ||
          (!points.empty() && (p.q <= points.back().q || p.length >= points.back().length)))
        return;
      points.push_back(p);
    }
    if (points.size() < 3 || !(extended > compressed && forceLimit > 0.))
      return;
    for (std::size_t i = 1; i < points.size(); ++i)
    {
      const auto &a = points[i-1], &e = points[i];
      const double d = e.q-a.q, m = -d*a.ratio, n = -d*e.ratio;
      spans.push_back({a.q, d, a.length, m, 3*(e.length-a.length)-2*m-n,
                       2*(a.length-e.length)+m+n});
    }
    low = points.front().q;
    high = points.back().q;
    if (!transport.Advertise("/terra_gz/suspension/tune", &SuspensionSystem::Tune, this))
      std::cerr << "Terra2 suspension: tuning service unavailable" << std::endl;
    std::cout << "Terra2 suspension: uncalibrated CAD-derived force system loaded"
              << std::endl;
  }

  public: void PreUpdate(const gz::sim::UpdateInfo &info,
                        gz::sim::EntityComponentManager &ecm) override
  {
    if (info.paused || spans.empty())
      return;
    if (!ready)
    {
      static constexpr std::array<const char *,4> corners{
        "front_left", "front_right", "rear_left", "rear_right"};
      for (std::size_t i=0; i<corners.size(); ++i)
      {
        joints[i] = gz::sim::Joint(model.JointByName(ecm,
                std::string(corners[i])+"_suspension_joint"));
        if (!joints[i].Valid(ecm))
          return;
      }
      for (auto &joint : joints)
      {
        joint.EnablePositionCheck(ecm);
        joint.EnableVelocityCheck(ecm);
      }
      ready = true;
    }
    {
      std::lock_guard<std::mutex> lock(tuningMutex);
      if (pending)
      {
        k = (*pending)[0];
        preload = (*pending)[1];
        compression = (*pending)[2];
        rebound = (*pending)[3];
        pending.reset();
      }
    }
    for (auto &joint : joints)
    {
      const auto position = joint.Position(ecm), velocity = joint.Velocity(ecm);
      const double q = position && !position->empty() ? (*position)[0] : 0.;
      const double speed = velocity && !velocity->empty() ? (*velocity)[0] : 0.;
      if (std::isfinite(q) && std::isfinite(speed))
        joint.SetForce(ecm, {-Force(q,speed)});
    }
  }

  private: bool Tune(const gz::msgs::Double_V &request, gz::msgs::Boolean &reply)
  {
    reply.set_data(false);
    if (request.data_size() != 4)
      return true;
    std::array<double,4> next;
    constexpr std::array<double,4> maxima{100000., .060, 2000., 2000.};
    for (int i = 0; i < 4; ++i)
    {
      next[i] = request.data(i);
      if (!std::isfinite(next[i]) || next[i] < 0. || next[i] > maxima[i])
        return true;
    }
    if (next[0] == 0.)
      return true;
    {
      std::lock_guard<std::mutex> lock(tuningMutex);
      pending = next;  // Switch all four coefficients together on the physics thread.
    }
    reply.set_data(true);
    return true;
  }

  private: double Force(double q,double speed) const
  {
    q = std::clamp(q,low,high);
    const auto after = std::upper_bound(spans.begin(),spans.end(),q,
        [](double value,const Span &span) { return value < span.q; });
    const auto &s = *(after-1);
    const double u = (q-s.q)/s.d;
    const double length = s.y+u*(s.m+u*(s.c+u*s.b));
    const double r = -(s.m+u*(2*s.c+3*u*s.b))/s.d;
    const double stroke = std::clamp(extended-length,0.,extended-compressed);
    const double damper = speed >= 0. ? compression : rebound;
    return std::clamp(r*(k*std::max(0.,preload+stroke)+damper*r*speed),-forceLimit,forceLimit);
  }

  private: gz::sim::Model model{gz::sim::kNullEntity};
  private: std::array<gz::sim::Joint,4> joints{
    gz::sim::Joint(gz::sim::kNullEntity), gz::sim::Joint(gz::sim::kNullEntity),
    gz::sim::Joint(gz::sim::kNullEntity), gz::sim::Joint(gz::sim::kNullEntity)};
  private: std::vector<Span> spans;
  private: double low=0., high=0., k=0., preload=0., compression=0., rebound=0.,
                  extended=0., compressed=0., forceLimit=0.;
  private: bool ready=false;
  private: std::mutex tuningMutex;
  private: std::optional<std::array<double,4>> pending;
  private: gz::transport::Node transport;
};
}

GZ_ADD_PLUGIN(terra::SuspensionSystem, gz::sim::System,
    terra::SuspensionSystem::ISystemConfigure,
    terra::SuspensionSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(terra::SuspensionSystem, "terra::SuspensionSystem")
