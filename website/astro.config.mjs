import { defineConfig } from 'astro/config';
import starlight from '@astrojs/starlight';
import { prepareSandbox } from './sandbox.mjs';

export default defineConfig({
  site: 'https://frankorz.com',
  base: '/hodox',
  publicDir: './.astro/public',
  integrations: [
    {
      name: 'hodox-sandbox',
      hooks: {
        'astro:config:setup': ({ command }) => {
          if (command === 'dev' || command === 'build') prepareSandbox();
        },
      },
    },
    starlight({
      title: 'hodox',
      logo: { src: './src/assets/hodox-mark.svg' },
      favicon: '/hodox-mark.svg',
      editLink: { baseUrl: 'https://github.com/Latias94/hodox/edit/main/website/' },
      expressiveCode: { themes: ['github-dark-default', 'github-light-default'] },
      customCss: ['./src/styles/custom.css'],
      components: {
        Hero: './src/components/Hero.astro',
        SocialIcons: './src/components/SocialIcons.astro',
        ThemeProvider: './src/components/ThemeProvider.astro',
      },
      sidebar: [
        { label: 'Getting started', items: [
          'getting-started/installation', 'getting-started/quickstart', 'getting-started/feature-flags',
        ] },
        { label: 'Concepts', items: [
          'concepts', 'concepts/determinism-and-precision', 'concepts/seams-and-clearance',
          'concepts/cow-and-carving', 'concepts/moving-islands', 'concepts/hodx-wire-formats',
        ] },
        { label: 'Guides', items: [
          'guides', 'guides/grid-navigation', 'guides/host-integration', 'guides/baking-and-cooking',
          'guides/local-avoidance', 'guides/ecosystem',
        ] },
        'examples',
        { label: 'Benchmarks & scope', items: [
          'benchmarks/benchmarks', 'benchmarks/qualification', 'benchmarks/non-goals',
        ] },
        { label: 'Reference', items: [
          'reference/sandbox', 'reference/crates-and-msrv', 'reference/contributing',
        ] },
      ],
    }),
  ],
});
