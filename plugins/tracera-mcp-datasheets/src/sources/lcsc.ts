/**
 * LCSC public product detail endpoint (key-less). Used for the datasheet PDF URL,
 * manufacturer, package, stock and price of an exact `Cxxxx` code.
 */

import { normalizeLcsc } from "../cache.ts";
import { safeFetchJson } from "../net.ts";
import { type Loaded, loadJson } from "./store.ts";

export interface LcscDetail {
  code?: number;
  result?: {
    productCode?: string;
    productModel?: string;
    productNameEn?: string;
    brandNameEn?: string;
    encapStandard?: string;
    catalogName?: string;
    stockNumber?: number;
    pdfUrl?: string | null;
    productIntroEn?: string;
    productPriceList?: Array<{ ladder?: number; usdPrice?: number; productPrice?: string }>;
  } | null;
}

export const LCSC_DETAIL_BASE = "https://wmsc.lcsc.com/ftps/wm/product/detail";

export async function getLcscDetail(rawCode: string): Promise<Loaded<LcscDetail>> {
  const code = normalizeLcsc(rawCode);
  return loadJson<LcscDetail>(
    "lcsc",
    code,
    async () => {
      const full = await safeFetchJson<LcscDetail>(`${LCSC_DETAIL_BASE}?productCode=${code}`);
      const r = full?.result;
      if (!r) throw new Error(`LCSC has no product ${code}`);
      // Store a trimmed, deterministic subset.
      return {
        code: 200,
        result: {
          productCode: r.productCode,
          productModel: r.productModel,
          productNameEn: r.productNameEn,
          brandNameEn: r.brandNameEn,
          encapStandard: r.encapStandard,
          catalogName: r.catalogName,
          stockNumber: r.stockNumber,
          pdfUrl: r.pdfUrl ?? null,
          productIntroEn: r.productIntroEn,
          productPriceList: (r.productPriceList ?? []).slice(0, 2).map((p) => ({
            ladder: p.ladder,
            usdPrice: p.usdPrice,
            productPrice: p.productPrice,
          })),
        },
      };
    },
    (v) => !!v?.result && typeof v.result === "object"
  );
}
