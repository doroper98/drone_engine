// 공통: 값 계산
dash.calc('pending_cr', {
  title: '검토 대기 CR 수', description: '변경 요청 중 상태가 검토 대기인 건수',
  inputs: ['changes'], fn: (changes) => changes.filter((c) => c.status === '검토 대기').length,
});
dash.calc('task_tally', {
  title: '작업 상태별 건수', description: '작업 목록을 상태별로 센 값',
  inputs: ['tasks'], fn: (tasks) => ['완료', '진행 중', '결정 대기', '미착수'].map((s) => ({status: s, n: tasks.filter((t) => t.status === s).length})),
});
dash.calc('verdict_tally', {
  title: '가정 판정별 건수', description: '가정 검증 목록을 판정별로 센 값',
  inputs: ['assumptions'], fn: (assumptions) => ['확인', '부분 확인', '수정', '반증', '미검증'].map((v) => ({verdict: v, n: assumptions.filter((a) => a.verdict === v).length})),
});
dash.calc('mass_by_group', {
  title: '질량 그룹별 합계', description: '부품 목록의 질량을 그룹별로 더하고 전체 대비 비율을 붙인 값',
  inputs: ['mass_items'], fn: (mass_items) => {
    const total = mass_items.reduce((s, r) => s + Number(r.m_kg), 0);
    const order = ['배터리', '화물', '구조', '추진', '유로', '전기'];
    return order.map((g) => {
      const m = mass_items.filter((r) => r.group === g).reduce((s, r) => s + Number(r.m_kg), 0);
      return {group: g, m_kg: Math.round(m * 100) / 100, share: Math.round(m / total * 1000) / 10};
    });
  },
});

dash.calc('cg', {
  title: '무게중심 (만재)', description: '부품 목록의 질량가중 평균 좌표 [m], 팬 축·로터 면 원점',
  inputs: ['mass_items'], fn: (mass_items) => {
    const m = mass_items.reduce((s, r) => s + Number(r.m_kg), 0);
    const avg = (k) => Math.round(mass_items.reduce((s, r) => s + Number(r.m_kg) * Number(r[k]), 0) / m * 1000) / 1000;
    return [{x_m: avg('x'), y_m: avg('y'), z_m: avg('z')}];
  },
});

window.DZ = (() => {
  const st = {metric: 'E_Wh', variant: 'v1-8P (50.6 kg)', cat: '전체', played: {}};
  const tone = {
    '완료': 'ok', '진행 중': 'acc', '결정 대기': 'warn', '미착수': 'mut',
    '확인': 'ok', '부분 확인': 'warn', '수정': 'warn', '반증': 'bad', '미검증': 'mut',
    '베이스라인': 'ok', '승인 대기': 'warn', '작업 중': 'acc', '폐기': 'mut',
    '정상': 'ok', '주의': 'warn', '오류': 'bad', '미등록 변경': 'bad',
    '양호': 'ok', '한계': 'warn', '실패': 'bad', '권한 부족': 'bad',
    '검토 대기': 'warn', '승인': 'ok', '머지': 'ok', '반려': 'bad',
    '동결': 'ok', '동결 제안': 'warn', '후보': 'mut',
    '시험 검증': 'ok', '교차 검증': 'ok', '자체 점검': 'warn', '해당 없음': 'mut',
  };
  const toneVar = (t) => ({ok: 'var(--color-ok)', warn: 'var(--color-warn)', bad: 'var(--color-bad)', mut: 'var(--color-fg-muted)', acc: dash.colors[0]})[t] || 'var(--color-fg-muted)';
  function chip(text) {
    const s = document.createElement('span');
    const t = tone[text] || 'mut';
    s.className = 'dz-chip';
    s.style.color = toneVar(t);
    s.textContent = text;
    return s;
  }
  function el(tag, cls, text) {
    const e = document.createElement(tag);
    if (cls) e.className = cls;
    if (text != null) e.textContent = text;
    return e;
  }
  // 상태 처리: ok 면 {id: rows} 를, 아니면 null 을 돌려주고 자리를 채운다.
  function get(node, ids, empty) {
    const res = ids.map((id) => dash.data(id));
    if (res.every((r) => r.status !== 'loading')) node.classList.remove('dash-skeleton');
    if (res.some((r) => r.status === 'error' || r.status === 'missing')) {
      node.replaceChildren(el('p', 'dz-note', '이 부분의 데이터를 불러오지 못했습니다.'));
      return null;
    }
    if (res.some((r) => r.status !== 'ok')) { node.replaceChildren(empty === undefined ? '—' : empty); return null; }
    const out = {};
    ids.forEach((id, i) => { out[id] = res[i].data; });
    return out;
  }
  function tip(node) {
    let t = node.querySelector(':scope > .dz-tip');
    if (!t) { t = el('div', 'dz-tip'); t.hidden = true; node.appendChild(t); }
    return {
      show(evt, lines) {
        t.replaceChildren(...lines.map(([b, s]) => { const d = el('div'); d.appendChild(el('b', null, b)); if (s) { d.appendChild(document.createTextNode(' ')); d.appendChild(el('span', null, s)); } return d; }));
        t.hidden = false;
        const r = node.getBoundingClientRect();
        const x = evt.clientX - r.left, y = evt.clientY - r.top;
        const w = t.offsetWidth, h = t.offsetHeight;
        t.style.left = Math.max(0, Math.min(r.width - w, x + 12)) + 'px';
        t.style.top = Math.max(0, y - h - 10) + 'px';
      },
      hide() { t.hidden = true; },
    };
  }
  const fmt = (v, d = 1) => (v == null || v === '' ? '—' : Number(v).toLocaleString('ko-KR', {maximumFractionDigits: d, minimumFractionDigits: 0}));
  function animateOnce(key, sel) {
    if (st.played[key] || !window.matchMedia('(prefers-reduced-motion: no-preference)').matches) return;
    st.played[key] = true;
    sel.classed('dz-in', true);
  }
  return {st, chip, el, get, tip, fmt, tone, toneVar, animateOnce};
})();

// 머리: 숫자들
(() => {
  const {get, fmt} = window.DZ;
  const kpi = (key, digits) => (node) => {
    const d = get(node, ['kpi']);
    if (!d) return;
    const r = d.kpi.find((x) => x.key === key);
    node.textContent = r ? fmt(r.value, digits) : '—';
  };
  [['lede-mtow', 'mtow', 2], ['lede-xwind', 'xwind', 0], ['k-mtow', 'mtow', 2], ['k-hover', 'hover', 1], ['k-cruise', 'cruise', 2], ['k-range', 'range', 0], ['k-xwind', 'xwind', 0]]
    .forEach(([name, key, dg]) => dash.draw(name, kpi(key, dg)));
  dash.draw('lede-cr', (node) => {
    const r = dash.data('pending_cr');
    if (r.status !== 'loading') node.classList.remove('dash-skeleton');
    node.textContent = r.status === 'ok' ? String(r.data) : '—';
  });
  const man = (field, f) => (node) => {
    const d = get(node, ['manifest']);
    if (!d) return;
    const v = d.manifest[0] ? d.manifest[0][field] : null;
    node.textContent = v == null ? '—' : (f ? f(v) : String(v));
  };
  dash.draw('lede-err', man('errors'));
  dash.draw('stamp', man('rules'));
  dash.draw('tb-sha', man('registry_sha256'));
  dash.draw('tb-head', man('head'));
  dash.draw('tb-warn', man('warnings'));
  dash.draw('foot-sets', man('datasets'));
  dash.draw('tb-at', man('generated_at', (v) => {
    const t = new Date(v);
    if (isNaN(t)) return String(v);
    return new Intl.DateTimeFormat('ko-KR', {timeZone: 'Asia/Seoul', year: 'numeric', month: '2-digit', day: '2-digit', hour: '2-digit', minute: '2-digit', hour12: false}).format(t);
  }));
})();

// 01 진행
(() => {
  const {get, chip, el, toneVar, tone} = window.DZ;
  const tally = (calcId, key) => (node) => {
    const r = dash.data(calcId);
    if (r.status !== 'ok' || !Array.isArray(r.data)) { node.replaceChildren(); return; }
    node.replaceChildren(...r.data.filter((x) => x.n > 0).map((x) => {
      const d = el('div');
      d.style.flex = String(x.n);
      d.style.background = toneVar(tone[x[key]]);
      return d;
    }));
  };
  const legend = (calcId, key) => (node) => {
    const r = dash.data(calcId);
    if (r.status !== 'ok' || !Array.isArray(r.data)) { node.replaceChildren(); return; }
    node.replaceChildren(...r.data.map((x, i) => {
      const s = el('span');
      s.appendChild(chip(x[key]));
      const b = el('b', null, String(x.n));
      b.dataset.source = calcId; b.dataset.field = 'n'; b.dataset.row = String(i);
      s.appendChild(b);
      return s;
    }));
  };
  dash.draw('task-tally', tally('task_tally', 'status'));
  dash.draw('task-legend', legend('task_tally', 'status'));
  dash.draw('verdict-tally', tally('verdict_tally', 'verdict'));
  dash.draw('verdict-legend', legend('verdict_tally', 'verdict'));

  dash.draw('tasks', (node) => {
    const d = get(node, ['tasks'], '');
    if (!d) return;
    const order = {'진행 중': 0, '결정 대기': 1, '미착수': 2, '완료': 3};
    const rows = d.tasks.slice().sort((a, b) => (order[a.status] ?? 9) - (order[b.status] ?? 9));
    node.replaceChildren(...rows.map((t) => {
      const li = el('li');
      const tick = el('span', 'dz-tick', t.status === '완료' ? '✓' : (t.status === '진행 중' ? '•' : ''));
      tick.style.color = toneVar(tone[t.status]);
      tick.setAttribute('aria-hidden', 'true');
      const body = el('div');
      const title = el('div', 'dz-task-t', t.title);
      title.dataset.source = 'tasks'; title.dataset.field = 'title'; title.dataset.where = 'id=' + encodeURIComponent(t.id);
      const meta = el('div', 'dz-task-m');
      meta.appendChild(el('span', 'dz-id', t.id));
      const c = chip(t.status); c.dataset.source = 'tasks'; c.dataset.field = 'status'; c.dataset.where = 'id=' + encodeURIComponent(t.id);
      meta.appendChild(c);
      meta.appendChild(el('span', null, t.system));
      if (t.cr) meta.appendChild(el('span', 'dz-id', t.cr));
      if (t.result) { const r = el('span', null, t.result); r.dataset.source = 'tasks'; r.dataset.field = 'result'; r.dataset.where = 'id=' + encodeURIComponent(t.id); meta.appendChild(r); }
      body.append(title, meta);
      li.append(tick, body);
      return li;
    }));
  });

  dash.draw('assumptions', (node) => {
    const d = get(node, ['assumptions'], '');
    if (!d) return;
    node.replaceChildren(...d.assumptions.map((a) => {
      const tr = el('tr'); tr.dataset.key = a.id;
      const id = el('td'); id.appendChild(el('span', 'dz-id', a.id));
      const item = el('td', null, a.item);
      const as = el('td', 'dz-muted', a.assumed);
      const rs = el('td', null, a.result);
      const v = el('td'); v.appendChild(chip(a.verdict));
      tr.append(id, item, as, rs, v);
      return tr;
    }));
  });
})();

// 02 설계
(() => {
  const {get, el, tip, fmt, animateOnce} = window.DZ;
  dash.draw('compare', (node) => {
    const d = get(node, ['design_compare'], '');
    if (!d) return;
    const label = {'입력': '설계 입력', '트림': '정적 트림 · 제어 권한', '전원': '전원 (팩 후보 비교)'};
    const out = [];
    let g = null;
    d.design_compare.forEach((r) => {
      if (r.group !== g) {
        g = r.group;
        const tr = el('tr', 'dz-grp'); const td = el('td', null, label[g] || g); td.colSpan = 4; tr.appendChild(td); out.push(tr);
      }
      const tr = el('tr'); tr.dataset.key = r.param;
      tr.append(el('td', null, r.param), el('td', 'dz-n dz-muted', r.v0 || '—'), el('td', 'dz-n', r.v1_6p || '—'), el('td', 'dz-n dz-hl', r.v1_8p || '—'));
      out.push(tr);
    });
    node.replaceChildren(...out);
  });

  dash.draw('mass-bar', (node) => {
    const r = dash.data('mass_by_group');
    if (r.status !== 'loading') node.classList.remove('dash-skeleton');
    if (r.status !== 'ok' || !Array.isArray(r.data)) { node.replaceChildren(r.status === 'error' ? el('p', 'dz-note', '질량 데이터를 불러오지 못했습니다.') : '—'); return; }
    const rows = r.data;
    const W = node.clientWidth || 600;
    const H = 34;
    const x = d3.scaleLinear().domain([0, d3.sum(rows, (d) => d.m_kg)]).range([0, W]);
    const svg = d3.create('svg').attr('width', W).attr('height', H).attr('role', 'img').attr('aria-label', '질량 그룹별 누적 막대');
    let acc = 0;
    const t = tip(node);
    const segs = svg.selectAll('rect').data(rows).join('rect')
      .attr('x', (d) => { const v = x(acc); acc += d.m_kg; return v; })
      .attr('y', 0).attr('height', H).attr('width', (d) => Math.max(0, x(d.m_kg) - 2))
      .style('fill', (d, i) => dash.colors[i % dash.colors.length])
      .on('pointermove', (e, d) => t.show(e, [[d.group, fmt(d.m_kg, 2) + ' kg · ' + fmt(d.share) + ' %']]))
      .on('pointerleave', () => t.hide());
    animateOnce('mass', segs);
    const legend = el('div', 'dz-legend');
    legend.style.marginTop = '12px';
    rows.forEach((d, i) => {
      const s = el('span');
      const sw = el('i'); sw.style.cssText = 'display:inline-block;width:10px;height:10px;margin-right:6px;vertical-align:-1px;background:' + dash.colors[i % dash.colors.length];
      s.append(sw, document.createTextNode(d.group));
      const b = el('b', null, fmt(d.m_kg, 2)); b.dataset.source = 'mass_by_group'; b.dataset.field = 'm_kg'; b.dataset.row = String(i);
      s.append(b, document.createTextNode(' kg'));
      const p = el('span', 'dz-muted', fmt(d.share)); p.dataset.source = 'mass_by_group'; p.dataset.field = 'share'; p.dataset.row = String(i);
      s.append(document.createTextNode(' · '), p, document.createTextNode(' %'));
      legend.appendChild(s);
    });
    const hint = node.querySelector(':scope > .dz-tip');
    node.replaceChildren(svg.node(), legend);
    if (hint) node.appendChild(hint);
  });
})();

// 03 해석
(() => {
  const {st, get, el, tip, fmt, toneVar, tone, animateOnce} = window.DZ;
  const VAR = ['기존 (35 kg 가정)', 'v1-6P (45.1 kg)', 'v1-8P (50.6 kg)'];
  const VSHORT = {'기존 (35 kg 가정)': 'v0', 'v1-6P (45.1 kg)': 'v1-6P', 'v1-8P (50.6 kg)': 'v1-8P'};
  const SCN = {calm: '무풍', headwind: '정풍 8 m/s', crosswind_gust: '측풍 4 m/s + 돌풍'};
  const MET = {E_Wh: ['소비 에너지', 'Wh', 0, 1], P_peak: ['최대 축동력', 'kW', 1, 0.001], unmet_roll_t: ['롤 권한 부족', 's', 1, 1]};

  document.querySelectorAll('#missions-card [data-metric]').forEach((b) => b.addEventListener('click', () => {
    st.metric = b.dataset.metric;
    document.querySelectorAll('#missions-card [data-metric]').forEach((x) => x.setAttribute('aria-pressed', String(x === b)));
    dash.draw('missions');
  }));
  document.querySelectorAll('#envelope-card [data-variant]').forEach((b) => b.addEventListener('click', () => {
    st.variant = b.dataset.variant;
    document.querySelectorAll('#envelope-card [data-variant]').forEach((x) => x.setAttribute('aria-pressed', String(x === b)));
    dash.draw('envelope');
  }));

  function axisStyle(g) { g.classed('dz-axis', true); }

  dash.draw('missions', (node) => {
    const d = get(node, ['missions']);
    if (!d) return;
    const [mlabel, unit, dg, k] = MET[st.metric];
    const W = node.clientWidth || 400;
    const scen = Object.keys(SCN);
    const rowH = 66, top = 6, left = 0;
    const H = top + scen.length * rowH + 22;
    const max = d3.max(d.missions, (r) => Number(r[st.metric]) * k) || 1;
    const labW = 46;
    const x = d3.scaleLinear().domain([0, max * 1.12]).nice().range([labW, W - 8]);
    const svg = d3.create('svg').attr('width', W).attr('height', H);
    svg.append('g').attr('class', 'dz-gridl').selectAll('line').data(x.ticks(4)).join('line')
      .attr('x1', (v) => x(v)).attr('x2', (v) => x(v)).attr('y1', top).attr('y2', H - 20);
    svg.append('g').attr('transform', `translate(0,${H - 20})`).call(d3.axisBottom(x).ticks(4).tickSizeOuter(0)).call(axisStyle);
    const t = tip(node);
    scen.forEach((s, i) => {
      const g = svg.append('g').attr('transform', `translate(0,${top + i * rowH})`);
      g.append('text').attr('x', left).attr('y', 11).style('font-size', '12px').style('fill', 'var(--color-fg)').text(SCN[s]);
      VAR.forEach((v, j) => {
        const r = d.missions.find((m) => m.variant === v && m.scenario === s);
        if (!r) return;
        const val = Number(r[st.metric]) * k;
        const y = 18 + j * 15;
        g.append('text').attr('x', 0).attr('y', y + 9).style('font-size', '10.5px').style('fill', 'var(--cds-text-secondary)').style('font-family', 'var(--dz-mono)').text(VSHORT[v]);
        const bar = g.append('rect').attr('x', x(0)).attr('y', y).attr('height', 11).attr('width', Math.max(1, x(val) - x(0)))
          .style('fill', dash.colors[j % dash.colors.length]).attr('rx', 1)
          .on('pointermove', (e) => t.show(e, [[VSHORT[v] + ' · ' + SCN[s], ''], [fmt(val, dg) + ' ' + unit, mlabel]]))
          .on('pointerleave', () => t.hide());
        animateOnce('missions-' + i + j, bar);
        g.append('text').attr('x', x(val) + 5).attr('y', y + 9).style('font-size', '11px').style('fill', 'var(--color-fg)').style('font-variant-numeric', 'tabular-nums').text(fmt(val, dg));
      });
    });
    svg.append('text').attr('x', W - 8).attr('y', H - 2).attr('text-anchor', 'end').style('font-size', '11px').style('fill', 'var(--cds-text-secondary)').text(mlabel + ' [' + unit + ']');
    const keep = node.querySelector(':scope > .dz-tip');
    node.replaceChildren(svg.node());
    if (keep) node.appendChild(keep);
  });

  dash.draw('envelope', (node) => {
    const d = get(node, ['envelope']);
    if (!d) return;
    const rows = d.envelope.filter((r) => r.variant === st.variant);
    const cases = [...new Set(d.envelope.map((r) => r.case))];
    const winds = [...new Set(d.envelope.map((r) => Number(r.W)))].sort((a, b) => a - b);
    const W = node.clientWidth || 400;
    const labW = Math.min(130, W * 0.34), top = 22, cellH = 40;
    const cw = (W - labW) / winds.length;
    const H = top + cases.length * cellH + 4;
    const svg = d3.create('svg').attr('width', W).attr('height', H);
    winds.forEach((w, i) => svg.append('text').attr('x', labW + cw * i + cw / 2).attr('y', 13).attr('text-anchor', 'middle').style('font-size', '11.5px').style('fill', 'var(--cds-text-secondary)').text(w + ' m/s'));
    const t = tip(node);
    cases.forEach((c, j) => {
      const y = top + j * cellH;
      svg.append('text').attr('x', 0).attr('y', y + cellH / 2 + 4).style('font-size', '12px').style('fill', 'var(--color-fg)').text(c);
      winds.forEach((w, i) => {
        const r = rows.find((x) => x.case === c && Number(x.W) === w);
        if (!r) return;
        const col = toneVar(tone[r.verdict]);
        const g = svg.append('g').attr('transform', `translate(${labW + cw * i + 2},${y + 2})`);
        g.append('rect').attr('width', cw - 4).attr('height', cellH - 4).attr('rx', 3).style('fill', col).style('fill-opacity', 0.16).style('stroke', col).style('stroke-width', 1)
          .on('pointermove', (e) => t.show(e, [[c + ' · ' + w + ' m/s', ''], [r.verdict, '판정'], [fmt(r.pos, 1) + ' m', '최대 위치 이탈'], [fmt(r.t_roll, 2) + ' s', '롤 권한 부족']]))
          .on('pointerleave', () => t.hide());
        g.append('text').attr('x', (cw - 4) / 2).attr('y', 15).attr('text-anchor', 'middle').style('font-size', '11px').style('fill', col).style('pointer-events', 'none').text(r.verdict);
        g.append('text').attr('x', (cw - 4) / 2).attr('y', 29).attr('text-anchor', 'middle').style('font-size', '10.5px').style('fill', 'var(--color-fg)').style('font-variant-numeric', 'tabular-nums').style('pointer-events', 'none').text(fmt(r.pos, 1));
      });
    });
    const keep = node.querySelector(':scope > .dz-tip');
    node.replaceChildren(svg.node());
    if (keep) node.appendChild(keep);
  });

  dash.draw('ablation', (node) => {
    const d = get(node, ['abl_thickness']);
    if (!d) return;
    const rows = d.abl_thickness;
    const W = node.clientWidth || 400;
    const rowH = 46, top = 8, labW = 0;
    const H = top + rows.length * rowH + 24;
    const x = d3.scaleLinear().domain([0, d3.max(rows, (r) => Math.max(r.L_v0_mm, r.L_req_mm)) * 1.1]).nice().range([8, W - 12]);
    const svg = d3.create('svg').attr('width', W).attr('height', H);
    svg.append('g').attr('class', 'dz-gridl').selectAll('line').data(x.ticks(5)).join('line').attr('x1', (v) => x(v)).attr('x2', (v) => x(v)).attr('y1', top).attr('y2', H - 22);
    svg.append('g').attr('transform', `translate(0,${H - 22})`).call(d3.axisBottom(x).ticks(5).tickSizeOuter(0)).call(axisStyle);
    const t = tip(node);
    rows.forEach((r, i) => {
      const y = top + i * rowH;
      svg.append('text').attr('x', labW + 8).attr('y', y + 12).style('font-size', '12px').style('fill', 'var(--color-fg)').text(r.label);
      const cy = y + 28;
      const a = x(r.L_v0_mm), b = x(r.L_req_mm);
      const worse = r.L_req_mm > r.L_v0_mm;
      svg.append('line').attr('x1', a).attr('x2', b).attr('y1', cy).attr('y2', cy).style('stroke', worse ? 'var(--color-bad)' : 'var(--color-ok)').style('stroke-width', 3);
      svg.append('circle').attr('cx', a).attr('cy', cy).attr('r', 5).style('fill', 'var(--color-bg)').style('stroke', 'var(--color-fg-muted)').style('stroke-width', 2);
      svg.append('circle').attr('cx', b).attr('cy', cy).attr('r', 5.5).style('fill', worse ? 'var(--color-bad)' : 'var(--color-ok)')
        .on('pointermove', (e) => t.show(e, [[r.label, ''], [fmt(r.L_v0_mm, 1) + ' mm', 'v0 두께'], [fmt(r.L_req_mm, 1) + ' mm', '필요 두께'], [fmt(r.Tback_v0_C, 0) + ' °C', 'v0 두께의 120 s 바깥면']]))
        .on('pointerleave', () => t.hide());
      const right = Math.max(a, b);
      svg.append('text').attr('x', right + 9 > W - 70 ? Math.min(a, b) - 9 : right + 9).attr('text-anchor', right + 9 > W - 70 ? 'end' : 'start').attr('y', cy + 4)
        .style('font-size', '11px').style('fill', 'var(--color-fg)').style('font-variant-numeric', 'tabular-nums').text('× ' + fmt(r.ratio, 2));
    });
    svg.append('text').attr('x', W - 12).attr('y', H - 1).attr('text-anchor', 'end').style('font-size', '11px').style('fill', 'var(--cds-text-secondary)').text('벽 두께 [mm] · 빈 원 v0, 찬 원 필요');
    const keep = node.querySelector(':scope > .dz-tip');
    node.replaceChildren(svg.node());
    if (keep) node.appendChild(keep);
  });

  dash.draw('sens', (node) => {
    const d = get(node, ['abl_sensitivity']);
    if (!d) return;
    const rows = d.abl_sensitivity;
    const variants = [...new Set(rows.map((r) => r.variant))];
    const cases = [...new Set(rows.map((r) => r.case))];
    const labels = Object.fromEntries(rows.map((r) => [r.case, r.label]));
    const W = node.clientWidth || 400;
    const narrow = W < 460;
    const labW = narrow ? 0 : 170;
    const rowH = narrow ? 34 : 22, top = 6;
    const H = top + variants.length * rowH + 28;
    const x = d3.scaleLinear().domain([0, d3.max(rows, (r) => r.front_mm) * 1.08]).nice().range([labW + 6, W - 10]);
    const svg = d3.create('svg').attr('width', W).attr('height', H);
    svg.append('g').attr('class', 'dz-gridl').selectAll('line').data(x.ticks(5)).join('line').attr('x1', (v) => x(v)).attr('x2', (v) => x(v)).attr('y1', top).attr('y2', H - 26);
    svg.append('g').attr('transform', `translate(0,${H - 26})`).call(d3.axisBottom(x).ticks(5).tickSizeOuter(0)).call(axisStyle);
    const t = tip(node);
    variants.forEach((v, i) => {
      const y = top + i * rowH;
      const base = i === 0;
      svg.append('text').attr('x', narrow ? 6 : 0).attr('y', narrow ? y + 10 : y + rowH / 2 + 4).style('font-size', '11.5px')
        .style('fill', base ? 'var(--color-fg)' : 'var(--cds-text-secondary)').style('font-weight', base ? '600' : null).text(v);
      const cy = narrow ? y + 24 : y + rowH / 2;
      const vals = rows.filter((r) => r.variant === v);
      svg.append('line').attr('x1', x(d3.min(vals, (r) => r.front_mm))).attr('x2', x(d3.max(vals, (r) => r.front_mm))).attr('y1', cy).attr('y2', cy).style('stroke', 'var(--cds-chart-grid)').style('stroke-width', 1);
      vals.forEach((r) => {
        const j = cases.indexOf(r.case);
        svg.append('circle').attr('cx', x(r.front_mm)).attr('cy', cy).attr('r', base ? 5 : 4).style('fill', dash.colors[j % dash.colors.length]).style('stroke', 'var(--color-bg)').style('stroke-width', 1)
          .on('pointermove', (e) => t.show(e, [[v, ''], [r.label, ''], [fmt(r.front_mm, 2) + ' mm', '120 s 탄화 깊이'], [fmt(r.Ts_max_K, 0) + ' K', '표면 최고 온도']]))
          .on('pointerleave', () => t.hide());
      });
    });
    const legend = el('div', 'dz-legend');
    legend.style.marginTop = '6px';
    cases.forEach((c, j) => {
      const s = el('span'); const sw = el('i');
      sw.style.cssText = 'display:inline-block;width:9px;height:9px;border-radius:50%;margin-right:6px;background:' + dash.colors[j % dash.colors.length];
      s.append(sw, labels[c]); legend.appendChild(s);
    });
    legend.appendChild(el('span', 'dz-muted', '가로축: 120 s 탄화 깊이 [mm]'));
    const keep = node.querySelector(':scope > .dz-tip');
    node.replaceChildren(svg.node(), legend);
    if (keep) node.appendChild(keep);
  });
})();

// 04 데이터 · 05 형상
(() => {
  const {st, get, el, chip, tip, fmt, animateOnce} = window.DZ;
  const REPO = 'https://github.com/doroper98/drone_engine';

  dash.draw('files', (node) => {
    const d = get(node, ['ci'], '');
    if (!d) return;
    const rows = d.ci.filter((c) => c.category === '데이터');
    node.replaceChildren(...rows.map((c) => {
      const card = el('div', 'dz-file');
      card.dataset.source = 'ci'; card.dataset.field = 'name'; card.dataset.where = 'id=' + encodeURIComponent(c.id);
      const h = el('div', 'dz-node-h');
      h.append(el('span', 'dz-id', c.id), chip(c.status));
      const n = el('div', 'dz-file-n', c.name);
      const p = el('div', 'dz-file-p', c.paths);
      const s = el('div', 'dz-file-s');
      const f1 = el('span'); const b1 = el('b', null, String(c.files)); b1.dataset.source = 'ci'; b1.dataset.field = 'files'; b1.dataset.where = 'id=' + encodeURIComponent(c.id); f1.append(b1, ' 파일');
      const f2 = el('span'); const b2 = el('b', null, fmt(c.size_kb, 1)); b2.dataset.source = 'ci'; b2.dataset.field = 'size_kb'; b2.dataset.where = 'id=' + encodeURIComponent(c.id); f2.append(b2, ' KB');
      const f3 = el('span'); const b3 = el('b', null, fmt(c.csv_rows, 0)); b3.dataset.source = 'ci'; b3.dataset.field = 'csv_rows'; b3.dataset.where = 'id=' + encodeURIComponent(c.id); f3.append(b3, ' CSV 행');
      const f4 = el('span', 'dz-mono dz-muted', c.version + ' @ ' + c.ref);
      s.append(f1, f2, f3, f4);
      card.append(h, n, p, s);
      return card;
    }));
  });

  dash.draw('layout', (node) => {
    const d = get(node, ['mass_items', 'geometry', 'cg']);
    if (!d) return;
    const G = Object.fromEntries(d.geometry.map((r) => [r.key, Number(r.value)]));
    const items = d.mass_items;
    const W = node.clientWidth || 600;
    const side = W >= 760;
    const panelW = side ? (W - 24) / 2 : W;
    const xr = [Math.min(G.X_TAIL_NOZZLE, -1.15) - 0.08, G.X_NOSE + 0.1];
    const yr = [-G.B_WING / 2 - 0.08, G.B_WING / 2 + 0.08];
    const zr = [G.DUCT_Z_TOP - 0.22, G.Z_GROUND + 0.08];
    const k = (panelW - 12) / (xr[1] - xr[0]);
    const kTop = Math.min(k, 230 / (yr[1] - yr[0]));
    const hTop = (yr[1] - yr[0]) * kTop, hSide = (zr[1] - zr[0]) * kTop;
    const H = side ? Math.max(hTop, hSide) + 30 : hTop + hSide + 62;
    const svg = d3.create('svg').attr('width', W).attr('height', H);
    const groups = [...new Set(items.map((r) => r.group))];
    const col = (g) => dash.colors[groups.indexOf(g) % dash.colors.length];
    const rad = d3.scaleSqrt().domain([0, d3.max(items, (r) => r.m_kg)]).range([2.5, 15]);
    const t = tip(node);
    const xpix = (x) => (x - xr[0]) * kTop + 6;
    const outline = {fill: 'none', stroke: 'var(--cds-chart-reference)', 'stroke-width': 1.2};
    const sty = (s, o) => { Object.entries(o).forEach(([a, v]) => s.style(a, v)); return s; };

    function panel(ox, oy, title, vert, vr) {
      const g = svg.append('g').attr('transform', `translate(${ox},${oy})`);
      g.append('text').attr('x', 6).attr('y', -8).style('font-size', '11px').style('font-family', 'var(--dz-mono)').style('letter-spacing', '0.08em').style('fill', 'var(--cds-text-secondary)').text(title);
      const ypix = (v) => (v - vr[0]) * kTop;
      g.append('rect').attr('x', 0).attr('y', 0).attr('width', (xr[1] - xr[0]) * kTop + 12).attr('height', (vr[1] - vr[0]) * kTop).style('fill', 'none').style('stroke', 'var(--color-border-line)');
      // 축선
      sty(g.append('line').attr('x1', xpix(xr[0])).attr('x2', xpix(xr[1])).attr('y1', ypix(0)).attr('y2', ypix(0)), {stroke: 'var(--cds-chart-grid)', 'stroke-dasharray': '6 3 1 3'});
      sty(g.append('line').attr('x1', xpix(0)).attr('x2', xpix(0)).attr('y1', 0).attr('y2', (vr[1] - vr[0]) * kTop), {stroke: 'var(--cds-chart-grid)', 'stroke-dasharray': '6 3 1 3'});
      return {g, ypix};
    }
    // 평면도 (x 오른쪽 전방, y 아래쪽 우측)
    const top = panel(0, 22, 'TOP · x–y (아래가 우측 날개)', 'y', yr);
    const wLE = G.X_WING_AC + 0.25 * G.C_WING, wTE = wLE - G.C_WING;
    [[1], [-1]].forEach(([s]) => {
      sty(top.g.append('rect').attr('x', xpix(wTE)).attr('width', G.C_WING * kTop)
        .attr('y', top.ypix(s > 0 ? G.Y_WING_ROOT : -G.B_WING / 2)).attr('height', (G.B_WING / 2 - G.Y_WING_ROOT) * kTop), outline);
    });
    sty(top.g.append('line').attr('x1', xpix(G.X_TAIL_NOZZLE)).attr('x2', xpix(G.X_NOSE)).attr('y1', top.ypix(0)).attr('y2', top.ypix(0)), {...outline, 'stroke-width': 2});
    [[G.X_NOSE, '기수', 'end'], [G.X_TAIL_NOZZLE, '후미 노즐', 'start']].forEach(([xv, lab, anc]) => {
      top.g.append('text').attr('x', xpix(xv)).attr('y', top.ypix(0) - 6).attr('text-anchor', anc).style('font-size', '10px').style('fill', 'var(--cds-text-secondary)').text(lab);
    });
    sty(top.g.append('circle').attr('cx', xpix(0)).attr('cy', top.ypix(0)).attr('r', G.DUCT_OD / 2 * kTop), outline);
    sty(top.g.append('circle').attr('cx', xpix(0)).attr('cy', top.ypix(0)).attr('r', G.FAN_D / 2 * kTop), {...outline, 'stroke-dasharray': '2 3'});
    // 측면도 (z 아래쪽)
    const oy2 = side ? 22 : hTop + 56;
    const ox2 = side ? panelW + 24 : 0;
    const sv = panel(ox2, oy2, 'SIDE · x–z', 'z', zr);
    sty(sv.g.append('rect').attr('x', xpix(-G.DUCT_OD / 2)).attr('width', G.DUCT_OD * kTop).attr('y', sv.ypix(G.DUCT_Z_TOP)).attr('height', G.DUCT_H * kTop), outline);
    sty(sv.g.append('line').attr('x1', xpix(wTE)).attr('x2', xpix(wLE)).attr('y1', sv.ypix(G.Z_WING)).attr('y2', sv.ypix(G.Z_WING)), {...outline, 'stroke-width': 2.4});
    sty(sv.g.append('line').attr('x1', xpix(xr[0])).attr('x2', xpix(xr[1])).attr('y1', sv.ypix(G.Z_GROUND)).attr('y2', sv.ypix(G.Z_GROUND)), {stroke: 'var(--color-fg-muted)', 'stroke-width': 1});
    sv.g.append('text').attr('x', xpix(xr[1]) - 4).attr('y', sv.ypix(G.Z_GROUND) - 4).attr('text-anchor', 'end').style('font-size', '10px').style('fill', 'var(--cds-text-secondary)').text('지면 (착지)');
    // CG
    const c0 = d.cg[0] || {x_m: 0, y_m: 0, z_m: 0};
    const cg = {x: c0.x_m, y: c0.y_m, z: c0.z_m};

    [[top, 'y'], [sv, 'z']].forEach(([p, ax]) => {
      const sorted = items.slice().sort((a, b) => b.m_kg - a.m_kg);
      const dots = p.g.selectAll('circle.dz-p').data(sorted).join('circle').attr('class', 'dz-p')
        .attr('cx', (r) => xpix(r.x)).attr('cy', (r) => p.ypix(r[ax])).attr('r', (r) => rad(r.m_kg))
        .style('fill', (r) => col(r.group)).style('fill-opacity', 0.78).style('stroke', 'var(--color-bg)').style('stroke-width', 1)
        .on('pointermove', (e, r) => t.show(e, [[r.name, ''], [r.group + ' · ' + fmt(r.m_kg, 2) + ' kg', ''], ['x ' + fmt(r.x, 2) + ' · y ' + fmt(r.y, 2) + ' · z ' + fmt(r.z, 2) + ' m', '등급 ' + r.grade]]))
        .on('pointerleave', () => t.hide());
      animateOnce('layout-' + ax, dots);
      const c = p.g.append('g').attr('transform', `translate(${xpix(cg.x)},${p.ypix(cg[ax])})`).style('pointer-events', 'none');
      c.append('circle').attr('r', 7).style('fill', 'var(--color-bg)').style('stroke', 'var(--color-fg)').style('stroke-width', 1.5);
      c.append('path').attr('d', 'M0,-7A7,7 0 0,1 7,0L0,0Z M0,7A7,7 0 0,1 -7,0L0,0Z').style('fill', 'var(--color-fg)');
    });
    const legend = el('div', 'dz-legend');
    legend.style.marginTop = '8px';
    groups.forEach((g) => {
      const s = el('span'); const sw = el('i');
      sw.style.cssText = 'display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:6px;vertical-align:-1px;background:' + col(g);
      s.append(sw, g); legend.appendChild(s);
    });
    const cgl = el('span', 'dz-muted', '◐ 무게중심 x ');
    const cx = el('b', null, fmt(cg.x, 3)); cx.dataset.source = 'cg'; cx.dataset.field = 'x_m'; cx.dataset.row = '0';
    const cz = el('b', null, fmt(cg.z, 3)); cz.dataset.source = 'cg'; cz.dataset.field = 'z_m'; cz.dataset.row = '0';
    cgl.append(cx, document.createTextNode(' · z '), cz, document.createTextNode(' m'));
    legend.appendChild(cgl);
    const keep = node.querySelector(':scope > .dz-tip');
    node.replaceChildren(svg.node(), legend);
    if (keep) node.appendChild(keep);
  });

  dash.draw('flow', (node) => {
    const d = get(node, ['baselines', 'changes'], '');
    if (!d) return;
    const mk = (b, isBl) => {
      const n = el('div', 'dz-node' + (isBl ? ' dz-bl' : ''));
      n.dataset.source = isBl ? 'baselines' : 'changes'; n.dataset.field = 'status'; n.dataset.where = 'id=' + encodeURIComponent(b.id);
      const h = el('div', 'dz-node-h');
      h.append(el('span', 'dz-id', b.id), chip(b.status));
      const tt = el('p', 'dz-node-t', isBl ? b.name : b.title);
      const e = el('p', 'dz-node-e', isBl ? (b.note || '') : b.effect);
      const m = el('div', 'dz-node-m');
      if (isBl) {
        m.append(el('span', null, b.ref ? '커밋 ' + b.ref : '커밋 미정'), el('span', null, b.date || '날짜 미정'));
        if (b.includes) m.appendChild(el('span', null, 'CI ' + b.includes + '개'));
        if (b.includes_cr) m.appendChild(el('span', null, '+ ' + b.includes_cr));
      } else {
        if (b.pr_url && /^https:\/\//.test(b.pr_url)) { const a = el('a', null, 'PR ' + b.pr); a.href = b.pr_url; a.target = '_blank'; a.rel = 'noopener'; m.appendChild(a); } else m.appendChild(el('span', null, b.pr));
        m.append(el('span', null, '커밋 ' + b.commits), el('span', null, '영향 CI ' + b.affects), el('span', null, b.system));
      }
      n.append(h, tt, e, m);
      return n;
    };
    const bl = d.baselines;
    const out = [];
    if (bl[0]) out.push(mk(bl[0], true));
    d.changes.forEach((c) => out.push(mk(c, false)));
    bl.slice(1).forEach((b) => out.push(mk(b, true)));
    node.replaceChildren(...out);
  });

  document.querySelectorAll('#ci-card [data-cat]').forEach((b) => b.addEventListener('click', () => {
    st.cat = b.dataset.cat;
    document.querySelectorAll('#ci-card [data-cat]').forEach((x) => x.setAttribute('aria-pressed', String(x === b)));
    dash.draw('ci');
  }));
  dash.draw('ci', (node) => {
    const d = get(node, ['ci'], '');
    if (!d) return;
    const rows = d.ci.filter((c) => st.cat === '전체' || c.category === st.cat);
    node.replaceChildren(...rows.map((c) => {
      const tr = el('tr'); tr.dataset.key = c.id;
      const id = el('td'); id.appendChild(el('span', 'dz-id', c.id));
      const name = el('td');
      name.appendChild(el('div', null, c.name));
      const sub = el('div', 'dz-file-p', c.paths + (c.pending ? ' · 대기 ' + c.pending : ''));
      name.appendChild(sub);
      const ver = el('td', 'dz-mono', c.version);
      const s = el('td'); s.appendChild(chip(c.status));
      const v = el('td'); v.appendChild(chip(c.verification));
      const ref = el('td', 'dz-mono dz-muted', c.ref);
      const ck = el('td'); ck.appendChild(chip(c.check));
      tr.append(id, name, ver, s, v, ref, ck);
      return tr;
    }));
  });

  dash.draw('issues', (node) => {
    const d = get(node, ['issues'], '');
    if (!d) return;
    node.replaceChildren(...d.issues.map((i, n) => {
      const li = el('li');
      const lv = {ok: '정상', warn: '주의', error: '오류'}[i.level] || i.level;
      li.appendChild(chip(lv));
      if (i.ci) li.appendChild(el('span', 'dz-id', i.ci));
      const m = el('span', null, i.message); m.dataset.source = 'issues'; m.dataset.field = 'message'; m.dataset.row = String(n);
      li.appendChild(m);
      return li;
    }));
  });
})();
