/**
 * Custom ShaderMaterial for gaussian-splat-like point cloud rendering.
 */
import * as THREE from 'three';
import { state } from './state.js';

export function resUniforms(pct) {
  const t = pct / 100;
  return {
    baseSize:  20 + (6 - 20) * t,
    maxPxSize: 70 + (28 - 70) * t,
    alphaMult: 0.35 + (1.0 - 0.35) * t,
  };
}

export function applySplatUniforms(mat, pct) {
  const u = resUniforms(pct);
  mat.uniforms.baseSize.value  = u.baseSize;
  mat.uniforms.maxPxSize.value = u.maxPxSize;
  mat.uniforms.alphaMult.value = u.alphaMult;
}

export function makeSplatMaterial() {
  const u = resUniforms(state.resPct);
  return new THREE.ShaderMaterial({
    uniforms: {
      baseSize:  { value: u.baseSize  },
      maxPxSize: { value: u.maxPxSize },
      alphaMult: { value: u.alphaMult },
    },
    vertexShader: `
      attribute vec3 color;
      varying   vec3 vColor;
      uniform float baseSize;
      uniform float maxPxSize;
      void main() {
        vColor = color;
        vec4 mv = modelViewMatrix * vec4(position, 1.0);
        gl_PointSize = clamp(baseSize * (1.5 / -mv.z), 1.0, maxPxSize);
        gl_Position  = projectionMatrix * mv;
      }
    `,
    fragmentShader: `
      varying vec3 vColor;
      uniform float alphaMult;
      void main() {
        vec2  uv = gl_PointCoord - 0.5;
        float r2 = dot(uv, uv) * 4.0;
        if (r2 > 1.0) discard;
        gl_FragColor = vec4(vColor, exp(-r2 * 2.5) * alphaMult);
      }
    `,
    transparent: true,
    depthWrite: false,
    vertexColors: false,
  });
}
