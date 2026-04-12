/**
 * Avatar panel scene: locked-position body view.
 */
import * as THREE from 'three';

export let avScene, avCamera, avRenderer;

export function initAvatarScene(container) {
  avScene = new THREE.Scene();
  avScene.background = new THREE.Color(0xf5f3f2);

  avCamera = new THREE.PerspectiveCamera(35, 1, 0.01, 50);
  avCamera.position.set(0.5, 1.1, 3.55);
  avCamera.lookAt(0, 0.85, 0);

  avRenderer = new THREE.WebGLRenderer({ antialias: true });
  avRenderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  container.appendChild(avRenderer.domElement);

  avScene.add(new THREE.AmbientLight(0xffffff, 0.7));
  const dirLight = new THREE.DirectionalLight(0xffffff, 0.7);
  dirLight.position.set(1, 3, 2);
  avScene.add(dirLight);

  const floor = new THREE.Mesh(
    new THREE.CircleGeometry(0.5, 32),
    new THREE.MeshBasicMaterial({ color: 0xe0dbd9, transparent: true, opacity: 0.5 })
  );
  floor.rotation.x = -Math.PI / 2;
  floor.position.y = 0.001;
  avScene.add(floor);
}

export function resizeAvatar(container) {
  const r = container.getBoundingClientRect();
  if (r.width > 0 && r.height > 0) {
    avCamera.aspect = r.width / r.height;
    avCamera.updateProjectionMatrix();
    avRenderer.setSize(r.width, r.height);
  }
}
