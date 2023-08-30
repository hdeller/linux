// SPDX-License-Identifier: GPL-2.0
/*
 * arch/parisc/mm/ioremap.c
 *
 * (C) Copyright 1995 1996 Linus Torvalds
 * (C) Copyright 2001-2019 Helge Deller <deller@gmx.de>
 * (C) Copyright 2005 Kyle McMartin <kyle@parisc-linux.org>
 */

#include <linux/vmalloc.h>
#include <linux/errno.h>
#include <linux/module.h>
#include <linux/io.h>
#include <linux/mm.h>

/*
 * Generic mapping function (not visible outside):
 */


/**
 * unmapped_area() - Find an area between the low_limit and the high_limit with
 * the correct alignment and offset, all from @info. Note: current->mm is used
 * for the search.
 *
 * @info: The unmapped area information including the range [low_limit -
 * high_limit), the alignment offset and mask.
 *
 * Return: A memory address or -ENOMEM.
 */
static unsigned long hppa_unmapped_area(struct vm_unmapped_area_info *info)
{
	unsigned long length, gap;
	unsigned long low_limit, high_limit;
	struct vm_area_struct *tmp;

	MA_STATE(mas, &init_mm.mm_mt, 0, 0); /* note init_mm */

	/* Adjust search length to account for worst case alignment overhead */
	length = info->length + info->align_mask;
	if (length < info->length)
		return -ENOMEM;

	low_limit = info->low_limit;
	high_limit = info->high_limit;
retry:
	if (mas_empty_area(&mas, low_limit, high_limit - 1, length))
		return -ENOMEM;

	gap = mas.index;
	gap += (info->align_offset - gap) & info->align_mask;
	tmp = mas_next(&mas, ULONG_MAX);
	if (tmp && (tmp->vm_flags & VM_GROWSDOWN)) { /* Avoid prev check if possible */
		if (vm_start_gap(tmp) < gap + length - 1) {
			low_limit = tmp->vm_end;
			mas_reset(&mas);
			goto retry;
		}
	} else {
		tmp = mas_prev(&mas, 0);
		if (tmp && vm_end_gap(tmp) > gap) {
			low_limit = vm_end_gap(tmp);
			mas_reset(&mas);
			goto retry;
		}
	}

	return gap;
}

/*
 * Remap an arbitrary physical address space into the kernel virtual
 * address space.
 *
 * NOTE! We need to allow non-page-aligned mappings too: we will obviously
 * have to convert them into an offset in a page-aligned mapping, but the
 * caller shouldn't need to know that small detail.
 */
void __iomem *ioremap(phys_addr_t phys_addr, unsigned long size)
{
	uintptr_t addr;
	struct vm_struct *area;
	unsigned long offset, last_addr;
	pgprot_t pgprot;

	struct vm_unmapped_area_info info;

#ifdef CONFIG_EISA
	unsigned long end = phys_addr + size - 1;
	/* Support EISA addresses */
	if ((phys_addr >= 0x00080000 && end < 0x000fffff) ||
	    (phys_addr >= 0x00500000 && end < 0x03bfffff))
		phys_addr |= F_EXTEND(0xfc000000);
#endif

	/* Don't allow wraparound or zero size */
	last_addr = phys_addr + size - 1;
	if (!size || last_addr < phys_addr)
		return NULL;

	/*
	 * Don't allow anybody to remap normal RAM that we're using..
	 */
	if (phys_addr < virt_to_phys(high_memory)) {
		char *t_addr, *t_end;
		struct page *page;

		t_addr = __va(phys_addr);
		t_end = t_addr + (size - 1);
	   
		for (page = virt_to_page(t_addr); 
		     page <= virt_to_page(t_end); page++) {
			if(!PageReserved(page))
				return NULL;
		}
	}

	pgprot = __pgprot(_PAGE_PRESENT | _PAGE_RW | _PAGE_DIRTY |
			  _PAGE_ACCESSED | _PAGE_NO_CACHE);

	/*
	 * Mappings have to be page-aligned
	 */
printk(" PHYS %#llx  size %#lx\n", phys_addr, size);
	offset = phys_addr & ~PAGE_MASK;
	phys_addr &= PAGE_MASK;
	size = PAGE_ALIGN(last_addr + 1) - phys_addr;

	/*
	 * Ok, go for it..
	 */
#if 0
	area = get_vm_area(size, VM_IOREMAP);
#else
	/*
	 * Search a memory region which suits the CPU cache aliasing
	 * requirements. Note that PA-RISC uses a VIPT cache.
	 * Basically that means that the physical address modulo SHM_COLOUR
	 * needs to be the same as virtual address modulo SHM_COLOUR.
	 */
	info.length = size;
	info.align_mask = PAGE_MASK & (SHM_COLOUR - 1);
	info.align_offset = phys_addr & (SHM_COLOUR - 1);
	info.flags = 0;
	info.low_limit = VMALLOC_START;
L1:
	info.high_limit = VMALLOC_END;
	addr = hppa_unmapped_area(&info);

	area = __get_vm_area_caller(size, GFP_KERNEL,
                     addr, addr + size, __builtin_return_address(0));
#endif
	if (IS_ERR_OR_NULL(area)) {
		printk("\nFAILED TO MAP TO %#lx.  Try next possible virtual address.\n", addr);
		// WARN_ON(1);
		info.low_limit = addr + size;
		if (info.low_limit < info.high_limit)
			goto L1;	/* try again */
		return NULL;
	}
	addr = (uintptr_t) area->addr;
printk("\n****  IOREMAP  phys_addr %#08llx  map to virtual addr %#08lx,  mask %#llx, len=%lu\n",
		phys_addr, addr, phys_addr & (SHM_COLOUR-1), size);

	if (ioremap_page_range(addr, addr + size, phys_addr, pgprot)) {
		vunmap(area->addr);
		return NULL;
	}

	return (void __iomem *) (offset + (char __iomem *)addr);
}
EXPORT_SYMBOL(ioremap);

void iounmap(volatile void __iomem *io_addr)
{
	unsigned long addr = (unsigned long)io_addr & PAGE_MASK;

	if (is_vmalloc_addr((void *)addr))
		vunmap((void *)addr);
}
EXPORT_SYMBOL(iounmap);

void __iomem *ioremap_prot(phys_addr_t phys_addr, size_t size,
				unsigned long prot)
{
	return generic_ioremap_prot(phys_addr, size, __pgprot(prot));
}
EXPORT_SYMBOL(ioremap_prot);
