# Gazebo Jetty Docker prototype

An opt-in, independent Gazebo smoke test for Apple Silicon Macs and other Docker
hosts. The default MuJoCo demo is unchanged. This prototype does **not** connect
the cameras, controller, rackets or robot arms.

## Version and portability

- **Gazebo Jetty LTS**, supported through May 2031, on Ubuntu 24.04.
- Native ARM64 on Apple Silicon; native AMD64 on typical Linux/Windows PCs.
  No forced AMD64 emulation, host X server or privileged container is needed.
- The desktop uses Xvfb, Openbox, x11vnc and noVNC. Open it in a browser.
- Mesa software rendering is selected deliberately: this portable baseline
  does not require a Linux GPU device to be available inside Docker Desktop.
  Apple GPU acceleration is not provided by this setup. Software rendering
  may be the dominant cost and real-time performance is **not guaranteed**.

Jetty has the longest currently published stable LTS lifecycle. Ubuntu 24.04 is
an officially supported Jetty binary platform. ROS is not installed in this
first prototype. For later ROS integration, the recommended Jetty pairing is
ROS 2 Lyrical / Ubuntu 26.04; Jazzy pairs with Harmonic instead.

Official references: [release support](https://gazebosim.org/docs/latest/releases/),
[Jetty packages](https://gazebosim.org/docs/jetty/install_ubuntu/),
[ROS compatibility](https://gazebosim.org/docs/latest/ros_installation/).

## Start on an Apple Silicon Mac

Install and start Docker Desktop with Linux containers, then from the repository
root run:

```sh
docker compose --profile gazebo up --build gazebo
```

The first build downloads Gazebo and desktop packages and can take a while.
Open:

<http://localhost:8777/vnc.html?autoconnect=true&resize=remote>

You should see the native Gazebo desktop and a world containing a floor, table,
solid net and orange 40 mm ball. The simulation starts unpaused: the ball drops
onto the table. Use Gazebo's reset controls to repeat the drop. This is a smoke
test, not a rally. Closing the browser does not stop the server.

Stop with Ctrl-C in the launch terminal. To remove just this stopped container:

```sh
docker compose --profile gazebo rm -f gazebo
```

The browser service has no authentication and is published on **127.0.0.1 only**.
Do not expose it publicly. Access to the desktop grants control of the container.
VNC port 5900 is internal and loopback-only.

The same launch works on Linux and Docker Desktop for Windows. The native Docker
host architecture is used automatically. Neither a platform override nor a host
display mount is required. Native GPU rendering on Linux is future work, not
part of this portable baseline.

## Measure speed before adding the controller

Gazebo's world statistics expose `real_time_factor`: approximately 1 means one
simulation second per wall-clock second; below 1 means simulation is falling
behind. The SDF requests a factor of 1, which is a target, not a measured result.

While the GUI container is running, in another terminal:

```sh
docker compose --profile gazebo exec gazebo gz topic -e -t /world/ping_pong_smoke/stats
```

Watch the reported factor after startup; stop the topic viewer with Ctrl-C.
Do not interpret the first sample or a paused simulation as steady-state speed.

For a separate **headless physics** run, stop the GUI service first, then:

```sh
docker compose --profile gazebo run --rm --no-deps gazebo gz sim -s -r -v 3 /opt/ping-pong-gazebo/smoke.sdf
```

This starts no desktop or image renderer and publishes no browser port. To read
its statistics, use `docker ps` to find the one-off container name, then run
`docker exec <container-name> gz topic -e -t /world/ping_pong_smoke/stats`.
Compare headless versus GUI performance on the same host. This measures a very
small world; cameras, arm dynamics and controller computation need separate
measurements when they are added. Record Docker CPU/memory allocation and host
architecture with results.

## Physics and controller boundary

`src/ping_pong_sim/data/gazebo/smoke.sdf` uses a 1 ms step, standard table
dimensions and a 2.7 g thin-shell ball inertia. It uses Gazebo's default contact
behavior. The solid net is a crude collider. There is no aerodynamic drag,
Magnus force, identified rubber response or camera sensor. No equivalence to
the versioned MuJoCo world profile or real materials is claimed.

The ball may settle rather than reproduce a calibrated bounce. A high real-time
factor does not validate impact accuracy. Before migrating return trials:

1. Validate and version Gazebo contact/aerodynamic behavior independently.
2. Add timestamped rendered camera observations; measure their rendering cost.
3. Adapt the controller to observations and timed commands, without feeding it
   privileged simulator state or simulator-based trial searches.
4. Add robot dynamics, joint-limited execution and collision checks.

## Verification status

Static world/configuration and repository packaging tests can run without
Gazebo. They do not establish a successful Docker build, native GUI rendering,
ARM64 runtime behavior or a real-time factor of 1. Docker is not installed in
the authoring environment, so those runtime gates remain unverified.

The container stage uses official apt repositories, selecting current Jetty
patch packages at build time. It is version-family pinned, not a fully
digest/package-lock reproducible image.
