/** @type {import('tailwindcss').Config} */
export default {
  content: ['./index.html', './src/**/*.{ts,tsx}'],
  theme: {
    extend: {
      fontFamily: {
        display: ['"Space Grotesk"', 'system-ui', 'sans-serif'],
        mono: ['"JetBrains Mono"', 'ui-monospace', 'monospace'],
      },
      colors: {
        iron: {
          bg: '#0a0b0f',
          panel: '#12141c',
          border: '#1f2330',
          accent: '#ff3b3b',
          good: '#22d39a',
          warn: '#ffb020',
          bad: '#ff3b3b',
          text: '#e6e8ef',
          muted: '#6b7084',
        },
      },
    },
  },
  plugins: [],
}

