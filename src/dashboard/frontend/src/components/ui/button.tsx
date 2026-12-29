import { Slot } from '@radix-ui/react-slot'
import { cva, type VariantProps } from 'class-variance-authority'
import { twMerge } from 'tailwind-merge'
import type { ButtonHTMLAttributes } from 'react'

const variants = cva(
  'btn inline-flex items-center justify-center gap-2 rounded-md font-medium disabled:opacity-45',
  {
    variants: {
      variant: {
        default: 'btn-primary',
        secondary: 'btn-secondary',
        ghost: 'btn-ghost',
        destructive: 'btn-danger',
      },
    },
    defaultVariants: { variant: 'secondary' },
  },
)
export function Button({
  asChild,
  variant,
  className,
  ...props
}: ButtonHTMLAttributes<HTMLButtonElement> &
  VariantProps<typeof variants> & { asChild?: boolean }) {
  const Comp = asChild ? Slot : 'button'
  return (
    <Comp className={twMerge(variants({ variant }), className)} {...props} />
  )
}
