/** @type {import('tailwindcss').Config} */
export default {
  content: ['./index.html', './src/**/*.{ts,tsx}'],
  theme: {
    extend: {
      fontFamily: {
        display: ['"Press Start 2P"', 'monospace'],
        body: ['"VT323"', 'monospace'],
        mono: ['"VT323"', 'monospace'],
      },
      colors: {
        iron: {
          bg: '#020702',
          panel: '#050d05',
          border: '#0d2b0d',
          accent: '#00ff41',   // phosphor green — primary glow color
          good: '#00ff41',
          bad: '#ff3b3b',
          warn: '#ffa500',
          text: '#9fd99f',     // softer phosphor green for body text
          muted: '#2d6b2d',    // dim phosphor for secondary labels
          bright: '#ccffcc',   // near-white green for emphasis
        },
      },
      animation: {
        'blink': 'blink 1s step-end infinite',
        'flicker': 'flicker 8s linear infinite',
        'pulse-glow': 'pulseGlow 2s ease-in-out infinite',
      },
      keyframes: {
        blink: {
          '0%, 49%': { opacity: '1' },
          '50%, 100%': { opacity: '0' },
        },
        flicker: {
          '0%, 90%, 100%': { opacity: '1' },
          '92%': { opacity: '0.85' },
          '94%': { opacity: '1' },
          '96%': { opacity: '0.9' },
        },
        pulseGlow: {
          '0%, 100%': { opacity: '1' },
          '50%': { opacity: '0.7' },
        },
      },
    },
  },
  plugins: [],
}
