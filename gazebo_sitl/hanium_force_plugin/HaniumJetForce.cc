#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/plugin/Register.hh>
#include <gz/math/Vector3.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/boolean.pb.h>

#include <sdf/Element.hh>
#include <atomic>
#include <string>
#include <cmath>

using namespace gz;
using namespace sim;

class HaniumJetForce:
  public System,
  public ISystemConfigure,
  public ISystemPreUpdate
{
public:
  void Configure(const Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 EntityComponentManager &_ecm,
                 EventManager &) override
  {
    this->model = Model(_entity);

    this->linkName = _sdf->Get<std::string>("link_name", "base_link").first;
    this->forceN = _sdf->Get<double>("force", 9.0).first;
    this->angleDeg = _sdf->Get<double>("nozzle_down_deg", 5.0).first;
    this->duration = _sdf->Get<double>("duration", 3.0).first;
    this->triggerTopic = _sdf->Get<std::string>(
      "trigger_topic", "/hanium/spray_trigger").first;

    auto linkEntity = this->model.LinkByName(_ecm, this->linkName);
    this->link = Link(linkEntity);

    // Distance control (ROS 2 mission_manager) publishes a one-shot
    // gz.msgs.Boolean here once it confirms the 1 m hold, instead of this
    // plugin firing at a hardcoded simulation-time window.
    this->node.Subscribe(this->triggerTopic, &HaniumJetForce::OnTrigger, this);
  }

  void PreUpdate(const UpdateInfo &_info,
                 EntityComponentManager &_ecm) override
  {
    if (_info.paused)
      return;

    double t = std::chrono::duration<double>(_info.simTime).count();

    if (this->triggerPending.exchange(false))
    {
      this->triggered = true;
      this->triggerStartTime = t;
    }

    if (!this->triggered
        || t < this->triggerStartTime
        || t > this->triggerStartTime + this->duration)
      return;

    double rad = this->angleDeg * M_PI / 180.0;

    // 노즐 5도 아래 분사 → 반동은 뒤쪽 + 위쪽이라고 가정
    double fx = -this->forceN * std::cos(rad);
    double fy = 0.0;
    double fz = this->forceN * std::sin(rad);

    this->link.AddWorldForce(_ecm, math::Vector3d(fx, fy, fz));
  }

private:
  void OnTrigger(const msgs::Boolean &_msg)
  {
    if (_msg.data())
      this->triggerPending = true;
  }

  Model model{kNullEntity};
  Link link{kNullEntity};
  std::string linkName{"base_link"};
  std::string triggerTopic{"/hanium/spray_trigger"};

  transport::Node node;
  std::atomic<bool> triggerPending{false};
  bool triggered{false};
  double triggerStartTime{0.0};

  double forceN{9.0};
  double angleDeg{5.0};
  double duration{3.0};
};

GZ_ADD_PLUGIN(
  HaniumJetForce,
  System,
  HaniumJetForce::ISystemConfigure,
  HaniumJetForce::ISystemPreUpdate)
