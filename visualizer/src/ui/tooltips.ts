/**
 * Accessible interest-triggered tooltip & toggletip wiring following
 * modern-web-guidance (interest-triggered-tooltips).
 *
 * - Runs upfront before loading the `interestfor` polyfill so browse-mode screen readers
 *   see ARIA relations immediately.
 * - Syncs `aria-expanded` on owned toggletips via a single capturing `toggle` listener.
 * - Falls back `popover="hint"` toggletips to `popover="auto"` in `beforetoggle` on
 *   browsers lacking `popover="hint"` support (e.g. Safari).
 * - Conditionally loads the `interestfor` polyfill only when native support is absent.
 */

const ownedTriggers = new WeakSet<HTMLElement>();
let listenersAttached = false;

function normalizeText(text: string): string {
  return text.replace(/\s+/g, ' ').trim();
}

function getAccessibleName(el: HTMLElement): string {
  const labelledBy = el.getAttribute('aria-labelledby');
  if (labelledBy) {
    const parts = labelledBy
      .split(/\s+/)
      .map((id) => document.getElementById(id)?.textContent ?? '')
      .filter(Boolean);
    if (parts.length > 0) return normalizeText(parts.join(' '));
  }
  const ariaLabel = el.getAttribute('aria-label');
  if (ariaLabel) return normalizeText(ariaLabel);

  // Collect text content including img alt text
  let text = el.textContent ?? '';
  if (!normalizeText(text)) {
    const imgs = el.querySelectorAll('img[alt]');
    text = Array.from(imgs, (img) => img.getAttribute('alt') ?? '').join(' ');
  }
  if (normalizeText(text)) return normalizeText(text);

  const title = el.getAttribute('title');
  return title ? normalizeText(title) : '';
}

function isActivationInvokerFor(trigger: HTMLElement, targetId: string): boolean {
  return (
    trigger.getAttribute('popovertarget') === targetId ||
    trigger.getAttribute('commandfor') === targetId
  );
}

/**
 * Wires ARIA attributes for all `[interestfor]` triggers targeting a `[popover="hint"]`
 * within `root`. Safe to call again when dynamic content is inserted.
 */
export function wireHintTooltips(root: ParentNode = document): void {
  const triggers = root.querySelectorAll<HTMLElement>('[interestfor]');
  for (const trigger of triggers) {
    const targetId = trigger.getAttribute('interestfor');
    if (!targetId) continue;
    const hint = document.getElementById(targetId);
    if (!hint || hint.getAttribute('popover') !== 'hint') continue;

    const triggerName = getAccessibleName(trigger);
    const hintText = normalizeText(hint.textContent ?? '');

    if (triggerName && hintText && triggerName.toLowerCase() === hintText.toLowerCase()) {
      continue;
    }

    if (!hint.hasAttribute('role')) {
      hint.setAttribute('role', 'tooltip');
    }

    if (!triggerName) {
      if (!trigger.hasAttribute('aria-labelledby')) {
        trigger.setAttribute('aria-labelledby', targetId);
      }
    } else if (isActivationInvokerFor(trigger, targetId)) {
      if (!trigger.hasAttribute('aria-expanded')) {
        const isOpen = hint.matches(':popover-open');
        trigger.setAttribute('aria-expanded', String(isOpen));
        ownedTriggers.add(trigger);
      }
    } else if (!trigger.hasAttribute('aria-describedby')) {
      trigger.setAttribute('aria-describedby', targetId);
    }
  }
}

export async function initTooltips(): Promise<void> {
  // 1. Wire upfront ARIA before loading any polyfill
  wireHintTooltips(document);

  if (!listenersAttached) {
    listenersAttached = true;

    // 2. Sync aria-expanded from popover `toggle` (does not bubble -> capture phase)
    document.addEventListener(
      'toggle',
      (ev) => {
        const target = ev.target;
        if (!(target instanceof HTMLElement) || !target.id) return;
        const toggleEv = ev as ToggleEvent;
        const expanded = String(toggleEv.newState === 'open');
        const triggers = document.querySelectorAll<HTMLElement>(
          `[interestfor="${CSS.escape(target.id)}"]`
        );
        for (const trigger of triggers) {
          if (ownedTriggers.has(trigger)) {
            trigger.setAttribute('aria-expanded', expanded);
          }
        }
      },
      true
    );

    // 3. Fallback for browsers without `popover="hint"` (e.g. Safari):
    // Switch toggletips to `popover="auto"` in capturing `beforetoggle` so click-opened tips can dismiss.
    if (Object.hasOwn(HTMLElement.prototype, 'popover')) {
      const probe = document.createElement('div');
      probe.popover = 'hint';
      if (probe.popover !== 'hint') {
        document.addEventListener(
          'beforetoggle',
          (ev) => {
            const target = ev.target;
            if (!(target instanceof HTMLElement) || !target.id) return;
            const toggleEv = ev as ToggleEvent;
            const isToggletip =
              target.getAttribute('popover') === 'hint' &&
              document.querySelector(`[popovertarget="${CSS.escape(target.id)}"]`) !== null;
            if (toggleEv.newState === 'open' && isToggletip) {
              target.popover = 'auto';
            }
          },
          true
        );
      }
    }
  }

  // 4. Conditionally load the `interestfor` polyfill only when native support is missing
  if (!('interestForElement' in HTMLButtonElement.prototype)) {
    await import('interestfor');
  }
}
