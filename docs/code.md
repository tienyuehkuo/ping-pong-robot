# Readable code

The code should be simple enough to explain part by part.

- **One job for each node and package.** Its description in `package.xml` says it in one sentence.
- **Calculations apart from ROS.** Each node is a thin wrapper around plain code that can be tested without ROS,
  pictures or a network.
- **Names say what a thing means**, with units where they are not obvious: `STEP_S`, `off_middle_m`.
- **Show what depends on what.** Pass values as arguments. Group them only when they form one real idea, never just to
  make a list shorter.
- **One owner for everything that changes.**
- **Keep a formula in one piece**, also when it is long. Do not add helpers that only pass a call on. There is no limit
  on the length of a function.
- **Comments say why**, not what.
- **Settings live in `config/*.yaml`**, and a node refuses to start if one is missing.

Change the layout of code and what it does in separate commits. Do not weaken a test to make a change pass.

Check the layout of the Python code of the simulated table with `ruff`:

```sh
python -m ruff format --check simulation
```
