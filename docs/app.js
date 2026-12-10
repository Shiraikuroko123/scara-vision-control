const film = document.querySelector('#film');
const video = document.querySelector('#demo');
const filmLink = document.querySelector('#open-film');

if (film && filmLink && typeof film.showModal === 'function') {
  filmLink.addEventListener('click', (event) => {
    event.preventDefault();
    film.showModal();
    video.play().catch(() => {}); // The native player remains available if autoplay is restricted.
  });
  document.querySelector('#close-film').addEventListener('click', () => film.close());
  film.addEventListener('click', (event) => {
    if (event.target !== film) return;
    const bounds = film.getBoundingClientRect();
    if (event.clientX < bounds.left || event.clientX > bounds.right || event.clientY < bounds.top || event.clientY > bounds.bottom) film.close();
  });
  film.addEventListener('close', () => {
    video.pause();
    filmLink.focus({preventScroll: true});
  });
}

const horizontal = document.querySelector('#coord-u');
const vertical = document.querySelector('#coord-v');
const scope = document.querySelector('#scope');
const cursor = document.querySelector('#cursor');
const pixelU = document.querySelector('#u-value');
const pixelV = document.querySelector('#v-value');
const machineX = document.querySelector('#out-x');
const machineY = document.querySelector('#out-y');

const isEn = (document.documentElement.lang || '').toLowerCase().startsWith('en');

function updateCoordinates() {
  const u = horizontal.valueAsNumber;
  const v = vertical.valueAsNumber;
  // Fixed-plane calibration matrix from equation (7.1) of the thesis.
  const x = -0.081678 * u - 0.000254 * v + 180.434325;
  const y = -0.001022 * u + 0.080944 * v + 275.869569;
  pixelU.value = u;
  pixelV.value = v;
  horizontal.setAttribute('aria-valuetext', isEn ? `${u} px` : `${u} 像素`);
  vertical.setAttribute('aria-valuetext', isEn ? `${v} px` : `${v} 像素`);
  machineX.textContent = x.toFixed(2);
  machineY.textContent = y.toFixed(2);
  cursor.setAttribute('transform', `translate(${u} ${v})`);
}

horizontal.addEventListener('input', updateCoordinates);
vertical.addEventListener('input', updateCoordinates);
scope.addEventListener('click', (event) => {
  const bounds = scope.getBoundingClientRect();
  horizontal.valueAsNumber = Math.round((event.clientX - bounds.left) / bounds.width * 640);
  vertical.valueAsNumber = Math.round((event.clientY - bounds.top) / bounds.height * 400);
  updateCoordinates();
});
document.querySelector('#reset').addEventListener('click', () => {
  horizontal.valueAsNumber = 320;
  vertical.valueAsNumber = 200;
  updateCoordinates();
});
updateCoordinates();
