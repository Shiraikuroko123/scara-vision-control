(() => {
  let sequence = 0;
  const center = { x: 160, y: 240 };
  const offset = { x: 18, y: 6 };
  const scale = 4;

  class TaskPointDemo extends HTMLElement {
    connectedCallback() {
      if (this.dataset.ready) return;
      this.dataset.ready = 'true';
      const id = `taskpoint-${++sequence}`;
      this.innerHTML = `
        <div class="tp-instrument">
          <div class="tp-stage">
            <div class="tp-stage-title"><span>机械坐标系 · 俯视</span><span>几何示意</span></div>
            <svg class="tp-plot" viewBox="0 0 400 234" role="img" aria-labelledby="${id}-title ${id}-description">
              <title id="${id}-title">旋转工件与工具作用点</title>
              <desc id="${id}-description">工件绕固定的中心十字旋转。橙色圆点位于工件上的偏置位置，沿虚线圆弧移动。图下给出实时机械坐标。</desc>
              <g stroke="#a7b8ae" stroke-width=".8" fill="none" stroke-dasharray="5 5">
                <path d="M45 118H355 M200 12V222"/>
                <circle cx="200" cy="118" r="${Math.hypot(offset.x, offset.y) * scale}"/>
              </g>
              <g transform="translate(200 118)">
                <g data-part>
                  <path d="M-94 -39H81L95 -25V25L81 39H-81L-95 25V-25Z" fill="#c8dcd0" stroke="#15594c" stroke-width="2"/>
                  <path d="M-59 -21H-16 M-59 21H-16" stroke="#88aa99" stroke-width="1"/>
                  <g fill="#f7f7ef" stroke="#6c9280" stroke-width="1.5">
                    <circle cx="-72" cy="0" r="5.3"/><circle cx="72" cy="0" r="5.3"/>
                  </g>
                  <path d="M0 0L${offset.x * scale} ${-offset.y * scale}" stroke="#a34023" stroke-width="2" stroke-dasharray="3 3"/>
                  <g transform="translate(${offset.x * scale} ${-offset.y * scale})">
                    <circle r="8" fill="#fffaf2" stroke="#a34023" stroke-width="1.5"/>
                    <circle r="4.4" fill="#b04422"/>
                  </g>
                </g>
                <circle r="8.5" fill="#f7f7ef" stroke="#15594c" stroke-width="1.2"/>
                <path d="M-12 0H12 M0 -12V12" stroke="#15594c" stroke-width="1.8"/>
              </g>
              <g fill="none" stroke="#4c6156" stroke-width="1.4">
                <path d="M34 170V199H66 M31 175l3 -5 3 5 M60 196l6 3 -6 3"/>
                <path d="M318 196v5h40v-5"/>
              </g>
              <g fill="#4b5d52" font-size="11" font-family="monospace">
                <text x="24" y="165">+Y</text><text x="69" y="203">+X</text>
                <text x="338" y="217" text-anchor="middle">10 mm</text>
              </g>
            </svg>
            <div class="tp-legend">
              <span><i class="tp-center-mark" aria-hidden="true">+</i>工件中心</span>
              <span><i class="tp-target-mark" aria-hidden="true"></i>工具作用点</span>
            </div>
          </div>
          <div class="tp-controls">
            <div class="tp-angle">
              <label for="${id}-angle">工件转角</label>
              <output for="${id}-angle" data-angle aria-hidden="true"></output>
            </div>
            <input id="${id}-angle" type="range" min="0" max="179" value="30" step="1" aria-describedby="${id}-settings">
            <div class="tp-presets" role="group" aria-label="选择示例转角">
              ${[0, 45, 90, 135].map(angle => `<button type="button" data-preset="${angle}" aria-pressed="false">${angle}°</button>`).join('')}
            </div>
            <dl class="tp-readout">
              <div><dt>固定中心 <span>mm</span></dt><dd>(160, 240)</dd></div>
              <div><dt>工具作用点 <span>mm</span></dt><dd data-result></dd></div>
            </dl>
            <p class="tp-note" id="${id}-settings">示例设工件与工具同向，安装偏角为零。工具在工件局部坐标中的偏置为 (18, 6) mm。</p>
            <span class="tp-sr" aria-live="polite" data-announcement></span>
          </div>
        </div>`;

      const slider = this.querySelector('input');
      const part = this.querySelector('[data-part]');
      const angleText = this.querySelector('[data-angle]');
      const result = this.querySelector('[data-result]');
      const announcement = this.querySelector('[data-announcement]');
      const presets = Array.from(this.querySelectorAll('button'));
      const render = () => {
        const angle = Number(slider.value);
        const radians = angle * Math.PI / 180;
        const x = center.x + Math.cos(radians) * offset.x - Math.sin(radians) * offset.y;
        const y = center.y + Math.sin(radians) * offset.x + Math.cos(radians) * offset.y;
        // A positive mechanical rotation is counterclockwise; SVG's y axis points down.
        part.setAttribute('transform', `rotate(${-angle})`);
        angleText.value = `${angle}°`;
        result.textContent = `(${x.toFixed(1)}, ${y.toFixed(1)})`;
        slider.setAttribute('aria-valuetext', `${angle} 度`);
        presets.forEach(button => button.setAttribute('aria-pressed', String(Number(button.dataset.preset) === angle)));
      };
      const announce = () => {
        announcement.textContent = `${slider.value} 度时，工具作用点为 ${result.textContent} 毫米。`;
      };
      slider.addEventListener('input', render);
      slider.addEventListener('change', announce);
      presets.forEach(button => button.addEventListener('click', () => {
        slider.value = button.dataset.preset;
        render();
        announce();
      }));
      render();
    }
  }
  if (!customElements.get('task-point-demo')) customElements.define('task-point-demo', TaskPointDemo);
})();
