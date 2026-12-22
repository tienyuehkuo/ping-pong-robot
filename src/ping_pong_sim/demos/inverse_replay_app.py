"""HTTP/CLI adapter for native inverse replay and buffered playback."""

import argparse
from http.server import ThreadingHTTPServer
import json
import os
from ping_pong_sim.demos.demo_server import DemoStreamState, make_handler
from ping_pong_sim.demos.inverse_replay import (
    InverseShotReplay,
    SCALE_PRESETS,
    export_replay,
    export_scale_comparison,
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=int(os.environ.get('PORT', '8080')))
    parser.add_argument('--export-gif')
    parser.add_argument('--balls', type=int, default=2)
    parser.add_argument('--preset', choices=list(SCALE_PRESETS), default='balanced')
    parser.add_argument(
        '--search-budget-ms',
        type=float,
        default=20.0,
        help='Cooperative search budget only; excludes replay/render preparation',
    )
    parser.add_argument('--objectives', choices=['all', 'position_time'], default='all')
    parser.add_argument('--compare-scales', nargs='+', choices=list(SCALE_PRESETS))
    args = parser.parse_args()
    if args.objectives == 'position_time' and (args.preset != 'balanced' or args.compare_scales):
        parser.error('scale presets require all objectives; position_time uses fixed legacy scales')
    if args.export_gif and args.compare_scales:
        print(
            json.dumps(
                export_scale_comparison(
                    args.export_gif,
                    seed=args.seed,
                    presets=args.compare_scales,
                    search_budget_ms=args.search_budget_ms,
                ),
                indent=2,
            )
        )
        return
    if args.export_gif:
        print(
            json.dumps(
                export_replay(
                    args.export_gif,
                    balls=args.balls,
                    seed=args.seed,
                    preset=args.preset,
                    objectives=args.objectives,
                    search_budget_ms=args.search_budget_ms,
                ),
                indent=2,
            )
        )
        return
    if args.objectives == 'position_time':
        demo = InverseShotReplay(
            seed=args.seed, objectives='position_time', search_budget_ms=args.search_budget_ms
        )
        state = DemoStreamState(demo, camera='overview')
        state.playback_speed = 0.25
    else:
        from ping_pong_sim.demos.buffered_replay import BufferedReplayState

        state = BufferedReplayState(
            seed=args.seed, preset=args.preset, search_budget_ms=args.search_budget_ms
        )
    state.start()
    server = ThreadingHTTPServer((args.host, args.port), make_handler(state))
    print(f'Inverse replay viewer: http://localhost:{args.port}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        state.stop()


if __name__ == '__main__':
    main()
