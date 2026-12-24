#include <cmath>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include "ball_aerodynamics.hh"

int main(int argc, char **argv)
{
  try
  {
    if (argc != 2) throw std::runtime_error("fixture path required");
    std::ifstream input(argv[1]);
    const auto fixture = nlohmann::json::parse(input);
    for (const auto &c : fixture.at("cases"))
    {
      const auto &v=c.at("velocity"), &w=c.at("spin");
      for (auto it=c.at("profiles").begin(); it!=c.at("profiles").end(); ++it)
      {
        const auto actual = ping_pong_sim::BallAerodynamics(it.key()).Wrench(
            {v.at(0).get<double>(),v.at(1).get<double>(),v.at(2).get<double>()},
            {w.at(0).get<double>(),w.at(1).get<double>(),w.at(2).get<double>()});
        const auto &expected=it.value();
        for (size_t i=0; i<3; ++i)
          if (std::abs(actual.force[i]-expected.at("force").at(i).get<double>()) > 2e-11 ||
              std::abs(actual.torque[i]-expected.at("torque").at(i).get<double>()) > 2e-11)
            throw std::runtime_error(c.at("name").get<std::string>()+" "+it.key()+" wrench mismatch");
        if (actual.provisionalContinuation != expected.at("provisionalContinuation").get<bool>())
          throw std::runtime_error("continuation flag mismatch");
        const std::string regime = actual.provisionalContinuation ?
            "unsupported_published_regime" : actual.regime;
        if (regime != expected.at("regime").get<std::string>())
          throw std::runtime_error("regime mismatch");
      }
    }
    std::cout << "all native aerodynamic fixture cases passed\n";
    return 0;
  }
  catch (const std::exception &e) { std::cerr << e.what() << "\n"; return 1; }
}
