"""Opt-in stack ordering using complete full-clearance plans, with bounded top-block buffering.

Yields work to the existing script body. This module never sends a movement command itself.
"""
from dataclasses import replace

from . import steps as SP, stages as ST
from .session import FlowSession

MAX_CLEARINGS = 2


class StackBlocked(RuntimeError):
    pass


def pose(ctx):
    backend = ctx.make_backend()
    if backend is not None:
        return list(backend.readback())
    if ctx.really:
        ST._use_console(ctx.console)
        import console_step
        return list(console_step.status()['pose'])
    return list(ST.OBSERVE) + [30]


def blocks(ctx, levels):
    pending = [b['name'] for b in SP.order_blocks(ctx.scene) if b['name'] not in ctx.tower]
    attempt, cleared = 0, 0

    def prepared(name):
        nonlocal attempt
        attempt += 1
        obj = next((b for b in SP.blocks(ctx.scene) if b['name'] == name), None)
        if obj is None:
            raise StackBlocked(f'场景里找不到候选块 {name}')
        return dict(obj, _stack_attempt=f'stack-{attempt:03d}', _stack_start=pose(ctx),
                    _stack_tuning=dict(search=dict(grasp_tiers=['full'], fine_retry=dict(enabled=True)),
                                       execute=dict(grasp_openings=dict(enabled=True))))

    def probe(block, to):
        other = replace(ctx, sess=FlowSession(ctx.sess.path/'stack-probes'/block['_stack_attempt']),
                        block=dict(block), tower=list(ctx.tower), sorted=list(ctx.sorted))
        result = SP.plan(other, to=to, on='top' if to == 'stack' else None, levels=levels)
        ctx.sess.append('stack_order.jsonl',dict(event='probe',name=block['name'],to=to,
                        result=result.result,summary=result.summary,session=str(other.block_session().path),
                        tower=list(ctx.tower),clearings=cleared))
        return result, other.block

    while pending:
        if not ctx.tower:
            name = pending.pop(0)
            yield prepared(name)  # existing plan step establishes the base, without movement
            continue
        if len(ctx.tower) >= levels:
            return
        selected = None
        for name in pending:
            candidate = prepared(name)
            result, _ = probe(candidate, 'stack')
            if result.result == 'ok':
                selected = candidate
                break
        if selected is not None:
            pending.remove(selected['name'])
            yield selected
            # After clearing, the convergence target is a stable two-layer tower.
            # Do not dismantle it again merely to chase an optional third layer.
            if cleared and selected['name'] in ctx.tower and len(ctx.tower) >= 2:
                return
            continue
        if cleared >= MAX_CLEARINGS or len(ctx.tower) < 2:
            raise StackBlocked('剩余块完整规划均受阻，已到中转次数上限或没有可安全移走的塔顶')
        candidate = prepared(ctx.tower[-1])
        result, planned = probe(candidate, 'table')
        if result.result != 'ok':
            raise StackBlocked('塔顶没有通过完整规划的中转空位，停止')
        candidate['_stack_buffer'] = planned['to']['table_m']
        yield candidate
        if not ctx.block or not ctx.block.get('_stack_buffer_complete'):
            raise StackBlocked('中转未完成，停止，不继续抓取')
        cleared += 1
        ctx.sess.append('stack_order.jsonl',dict(event='buffer_completed',name=candidate['name'],
                        spot_m=candidate['_stack_buffer'],tower=list(ctx.tower),clearings=cleared))
